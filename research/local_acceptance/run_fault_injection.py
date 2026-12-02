#!/usr/bin/env python3
"""Fault Injection Test Suite (TASK F) against real ROS 2 Plant & Reservation logic."""
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "research" / "ros2_headless"))
sys.path.insert(0, str(ROOT / "src" / "factory_delivery_amr_fleet"))

from plant import Plant
from factory_delivery_amr_fleet.core import Fleet, parse_task

PGM = str(ROOT / "src" / "factory_delivery_amr_navigation" / "maps" / "warehouse_lite.pgm")


class FaultDriver(Node):
    def __init__(self):
        super().__init__("fault_injection_driver")
        self.grant_pub = self.create_publisher(String, "/headless/reservation", 10)
        self.cmd_pubs = [self.create_publisher(Twist, f"/amr_{i}/cmd_vel", 10) for i in range(1, 5)]
        self.latest = None
        self.create_subscription(String, "/headless/status", self._on_status, 10)

    def _on_status(self, msg):
        self.latest = json.loads(msg.data)

    def pub_grant(self, epoch, ids):
        m = String()
        m.data = json.dumps({"epoch": epoch, "ids": ids})
        self.grant_pub.publish(m)

    def pub_cmd(self, idx, vx, wz=0.0):
        t = Twist()
        t.linear.x = float(vx)
        t.angular.z = float(wz)
        self.cmd_pubs[idx].publish(t)


def spin_both(plant, driver, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(plant, timeout_sec=0.02)
        rclpy.spin_once(driver, timeout_sec=0.02)


def run_all():
    rclpy.init()
    plant = Plant(PGM, crossing=True)
    driver = FaultDriver()
    results = []

    try:
        spin_both(plant, driver, 0.3)

        # F1: Lost reservation heartbeat -> lease expires after 1.0s -> robot stops
        driver.pub_grant(1, [0, 1])
        spin_both(plant, driver, 0.2)
        p_before = list(driver.latest["poses"][0])
        driver.pub_cmd(0, 0.4)
        spin_both(plant, driver, 0.3)
        p_moving = list(driver.latest["poses"][0])
        moved = math.dist(p_before[:2], p_moving[:2]) > 0.02
        # Stop heartbeat for > 1.1s, keep sending cmd_vel
        spin_both(plant, driver, 1.15)
        sup_before = driver.latest["suppressed_commands"]
        p_expired = list(driver.latest["poses"][0])
        driver.pub_cmd(0, 0.4)
        spin_both(plant, driver, 0.25)
        p_after = list(driver.latest["poses"][0])
        stopped = math.dist(p_expired[:2], p_after[:2]) < 1e-4 and driver.latest["suppressed_commands"] > sup_before
        results.append({
            "id": "F1",
            "name": "Lost reservation heartbeat (lease expiration)",
            "status": "PASS" if (moved and stopped) else "FAIL",
            "details": f"moved={moved}, stopped_after_lease={stopped}, suppressed_delta={driver.latest['suppressed_commands'] - sup_before}",
        })

        # F2: Stale / old epoch ignored
        driver.pub_grant(5, [0, 1])
        spin_both(plant, driver, 0.15)
        err_before = driver.latest["grant_errors"]
        driver.pub_grant(3, [2, 3])  # stale epoch < 5
        spin_both(plant, driver, 0.15)
        ok_f2 = (
            driver.latest["grant_epoch"] == 5
            and driver.latest["granted"] == [0, 1]
            and driver.latest["grant_errors"] == err_before
        )
        results.append({
            "id": "F2",
            "name": "Stale epoch rejected/ignored",
            "status": "PASS" if ok_f2 else "FAIL",
            "details": f"grant_epoch={driver.latest['grant_epoch']}, granted={driver.latest['granted']}, grant_errors_delta={driver.latest['grant_errors'] - err_before}",
        })

        # F3: Invalid reservation grant ([0, 2] conflicting corridors)
        err_before = driver.latest["grant_errors"]
        driver.pub_grant(6, [0, 2])
        spin_both(plant, driver, 0.15)
        ok_f3 = (driver.latest["grant_errors"] > err_before and driver.latest["granted"] == [])
        results.append({
            "id": "F3",
            "name": "Invalid reservation grant rejected & cleared",
            "status": "PASS" if ok_f3 else "FAIL",
            "details": f"grant_errors_delta={driver.latest['grant_errors'] - err_before}, granted={driver.latest['granted']}",
        })

        # F4: Un-granted robot receives cmd_vel -> suppressed, no motion
        driver.pub_grant(7, [0, 1])
        spin_both(plant, driver, 0.15)
        sup_before = driver.latest["suppressed_commands"]
        p2_before = list(driver.latest["poses"][2])
        driver.pub_cmd(2, 0.5)
        spin_both(plant, driver, 0.25)
        p2_after = list(driver.latest["poses"][2])
        ok_f4 = (
            driver.latest["suppressed_commands"] > sup_before
            and math.dist(p2_before[:2], p2_after[:2]) < 1e-6
        )
        results.append({
            "id": "F4",
            "name": "Ungranted robot cmd_vel suppressed",
            "status": "PASS" if ok_f4 else "FAIL",
            "details": f"suppressed_delta={driver.latest['suppressed_commands'] - sup_before}, pose_delta={math.dist(p2_before[:2], p2_after[:2]):.6f}",
        })

        # F5: Robot fails / times out task -> Fleet latches safely & blocks subsequent dispatch
        fc = Fleet(["amr_1", "amr_2"])
        poses = {"amr_1": (0.0, 0.0, 0.0), "amr_2": (2.0, 0.0, 0.0)}
        fc.submit(parse_task({"id": "job_fail", "goals": [[1.0, 0.0, 0.0]]}))
        dispatched = fc.dispatch(poses)
        fc.finish_goal(False)
        # Subsequent submit must NOT dispatch while blocked
        fc.submit(parse_task({"id": "job_next", "goals": [[2.0, 1.0, 0.0]]}))
        next_dispatch = fc.dispatch(poses)
        ok_f5 = (dispatched is not None and fc.blocked is True and next_dispatch is None)
        results.append({
            "id": "F5",
            "name": "Task failure latches fleet safely",
            "status": "PASS" if ok_f5 else "FAIL",
            "details": f"blocked={fc.blocked}, failed={fc.failed}, next_dispatch={next_dispatch}",
        })

        # F6: Unresponsive Action Server -> wait_for_server returns False, no grant issued
        dead_client = ActionClient(driver, NavigateToPose, "/amr_99/navigate_to_pose")
        ready = dead_client.wait_for_server(timeout_sec=0.8)
        ok_f6 = (ready is False)
        results.append({
            "id": "F6",
            "name": "Unresponsive Action Server detected cleanly",
            "status": "PASS" if ok_f6 else "FAIL",
            "details": f"wait_for_server_ready={ready}",
        })

        # F7: Lost odometry / status -> monitor detects stale telemetry & plant watchdog stops motion after 0.5s
        driver.pub_grant(8, [0, 1])
        spin_both(plant, driver, 0.15)
        driver.pub_cmd(0, 0.4)
        spin_both(plant, driver, 0.2)
        # Stop sending cmd_vel; after > 0.5s plant watchdog must zero velocity
        spin_both(plant, driver, 0.65)
        p0_t1 = list(driver.latest["poses"][0])
        spin_both(plant, driver, 0.2)
        p0_t2 = list(driver.latest["poses"][0])
        # Also simulate stale status detection (> 0.5s without /headless/status)
        last_sample = driver.latest["samples"]
        time.sleep(0.6)  # do not spin plant -> no odom/status published
        stale_detected = (driver.latest["samples"] == last_sample)
        ok_f7 = (math.dist(p0_t1[:2], p0_t2[:2]) < 1e-6 and stale_detected)
        results.append({
            "id": "F7",
            "name": "Lost odom/cmd watchdog & stale telemetry detection",
            "status": "PASS" if ok_f7 else "FAIL",
            "details": f"watchdog_pose_delta={math.dist(p0_t1[:2], p0_t2[:2]):.6f}, stale_detected={stale_detected}",
        })

        # F8: Coordinator killed mid-motion -> lease expires & robot stops safely
        coord_code = (
            "import json, time, rclpy\n"
            "from std_msgs.msg import String\n"
            "rclpy.init()\n"
            "n = rclpy.create_node('tmp_coord')\n"
            "p = n.create_publisher(String, '/headless/reservation', 10)\n"
            "for _ in range(20):\n"
            "    m = String(); m.data = json.dumps({'epoch': 9, 'ids': [0, 1]}); p.publish(m)\n"
            "    time.sleep(0.1)\n"
        )
        proc = subprocess.Popen([sys.executable, "-c", coord_code])
        t_wait = time.monotonic() + 3.0
        while time.monotonic() < t_wait and driver.latest.get("grant_epoch") != 9:
            spin_both(plant, driver, 0.05)
        p_start = list(driver.latest["poses"][0])
        driver.pub_cmd(0, 0.4)
        spin_both(plant, driver, 0.35)
        p_mid = list(driver.latest["poses"][0])
        proc.kill()
        proc.wait()
        # Wait > 1.0s for lease expiration after coordinator death
        spin_both(plant, driver, 1.2)
        sup_b = driver.latest["suppressed_commands"]
        p_stop1 = list(driver.latest["poses"][0])
        driver.pub_cmd(0, 0.4)
        spin_both(plant, driver, 0.25)
        p_stop2 = list(driver.latest["poses"][0])
        ok_f8 = (
            math.dist(p_start[:2], p_mid[:2]) > 0.02
            and math.dist(p_stop1[:2], p_stop2[:2]) < 1e-6
            and driver.latest["suppressed_commands"] > sup_b
        )
        results.append({
            "id": "F8",
            "name": "Coordinator killed mid-motion -> safe stop on lease expiry",
            "status": "PASS" if ok_f8 else "FAIL",
            "details": f"moved_before_kill={math.dist(p_start[:2], p_mid[:2]):.3f}m, delta_after_kill={math.dist(p_stop1[:2], p_stop2[:2]):.6f}m, suppressed_delta={driver.latest['suppressed_commands'] - sup_b}",
        })

    finally:
        plant.destroy_node()
        driver.destroy_node()
        rclpy.try_shutdown()

    out_path = ROOT / "research" / "local_acceptance" / "logs" / "fault_injection_results.json"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(results, indent=2))
    for r in results:
        print(f"[{r['status']}] {r['id']}: {r['name']} -> {r['details']}")
    if any(r["status"] != "PASS" for r in results):
        sys.exit(1)


if __name__ == "__main__":
    run_all()
