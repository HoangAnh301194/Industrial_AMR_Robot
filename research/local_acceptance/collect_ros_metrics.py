#!/usr/bin/env python3
"""Collect real ROS 2 topic frequencies, TF tree, CLI checks, resource usage, and trajectory trace."""
import argparse
import json
import math
import os
import subprocess
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


class MetricsCollector(Node):
    def __init__(self, out_dir: Path):
        super().__init__("acceptance_metrics_collector")
        self.out_dir = out_dir
        self.t0 = time.monotonic()
        self.odom_times = [[] for _ in range(4)]
        self.scan_times = [[] for _ in range(4)]
        self.cmd_times = [[] for _ in range(4)]
        self.tf_edges = set()
        self.tf_ages = []
        self.status_trace = []
        self.grant_events = []
        self.last_epoch = None
        self.last_granted = None
        self.first_status_at = None

        for i in range(4):
            ns = f"/amr_{i+1}"
            self.create_subscription(Odometry, f"{ns}/odom", lambda m, idx=i: self._on_odom(idx, m), 20)
            self.create_subscription(LaserScan, f"{ns}/scan", lambda m, idx=i: self._on_scan(idx, m), qos_profile_sensor_data)
            self.create_subscription(Twist, f"{ns}/cmd_vel", lambda m, idx=i: self._on_cmd(idx, m), 20)

        self.create_subscription(TFMessage, "/tf", self._on_tf, 50)
        self.create_subscription(TFMessage, "/tf_static", self._on_tf, 50)
        self.create_subscription(String, "/headless/status", self._on_status, 20)
        self.create_subscription(String, "/headless/reservation", self._on_grant, 20)

    def _on_odom(self, idx, msg):
        self.odom_times[idx].append(time.monotonic())

    def _on_scan(self, idx, msg):
        self.scan_times[idx].append(time.monotonic())

    def _on_cmd(self, idx, msg):
        self.cmd_times[idx].append(time.monotonic())

    def _on_tf(self, msg):
        now_ns = self.get_clock().now().nanoseconds
        for t in msg.transforms:
            self.tf_edges.add((t.header.frame_id, t.child_frame_id))
            stamp_ns = t.header.stamp.sec * 1_000_000_000 + t.header.stamp.nanosec
            if stamp_ns > 0 and now_ns >= stamp_ns:
                self.tf_ages.append((now_ns - stamp_ns) / 1e9)

    def _on_grant(self, msg):
        now = time.monotonic() - self.t0
        try:
            d = json.loads(msg.data)
            ep = d.get("epoch")
            ids = d.get("ids")
            if ep != self.last_epoch or ids != self.last_granted:
                self.last_epoch = ep
                self.last_granted = ids
                self.grant_events.append({"t": round(now, 3), "epoch": ep, "ids": ids, "type": "grant_pub"})
        except Exception:
            pass

    def _on_status(self, msg):
        now = time.monotonic() - self.t0
        if self.first_status_at is None:
            self.first_status_at = now
        try:
            d = json.loads(msg.data)
            poses = d.get("poses", [])
            min_sep = d.get("min_separation_m")
            inst_sep = None
            if len(poses) == 4:
                inst_sep = min(math.dist(poses[i][:2], poses[j][:2]) for i in range(4) for j in range(i + 1, 4))
            self.status_trace.append({
                "t": round(now, 3),
                "poses": [[round(v, 4) for v in p] for p in poses],
                "inst_sep_m": round(inst_sep, 4) if inst_sep is not None else None,
                "min_sep_m": round(min_sep, 4) if min_sep is not None else None,
                "grant_epoch": d.get("grant_epoch"),
                "granted": d.get("granted"),
                "rejected_steps": d.get("rejected_steps"),
                "grant_errors": d.get("grant_errors"),
                "suppressed_commands": d.get("suppressed_commands"),
                "active_motion": d.get("active_motion"),
            })
        except Exception:
            pass


def sample_resources():
    """Sample ROS 2 / python / nav2 process count and total RSS (MB) and CPU%."""
    try:
        out = subprocess.check_output(
            ["ps", "-eo", "pid,pcpu,rss,comm,args", "--no-headers"],
            text=True,
        )
    except Exception:
        return {"proc_count": 0, "rss_mb": 0.0, "cpu_pct": 0.0}
    count = 0
    rss_kb = 0
    cpu = 0.0
    keywords = ("controller_server", "planner_server", "bt_navigator", "velocity_smoother",
                "behavior_server", "smoother_server", "waypoint_follower", "lifecycle_manager",
                "map_server", "plant.py", "crossing.py", "integration.py", "swarm_nav2_bridge")
    for line in out.splitlines():
        if any(k in line for k in keywords):
            parts = line.split(None, 4)
            if len(parts) >= 4:
                count += 1
                cpu += float(parts[1])
                rss_kb += int(parts[2])
    return {"proc_count": count, "rss_mb": round(rss_kb / 1024.0, 2), "cpu_pct": round(cpu, 2)}


def calc_freq(timestamps):
    if len(timestamps) < 2:
        return 0.0
    dt = timestamps[-1] - timestamps[0]
    if dt <= 0:
        return 0.0
    return round((len(timestamps) - 1) / dt, 2)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", required=True)
    p.add_argument("--duration", type=float, default=120.0)
    p.add_argument("--stop-file", default="")
    args = p.parse_args()

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = MetricsCollector(out_dir)

    res_samples = []
    next_res = time.monotonic()
    end = time.monotonic() + args.duration
    try:
        while time.monotonic() < end and rclpy.ok():
            if args.stop_file and Path(args.stop_file).exists():
                break
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if now >= next_res:
                res_samples.append({"t": round(now - node.t0, 2), **sample_resources()})
                next_res = now + 1.0
    except KeyboardInterrupt:
        pass

    summary = {
        "odom_hz": [calc_freq(t) for t in node.odom_times],
        "scan_hz": [calc_freq(t) for t in node.scan_times],
        "cmd_vel_hz": [calc_freq(t) for t in node.cmd_times],
        "tf_edges": sorted([f"{a}->{b}" for a, b in node.tf_edges]),
        "tf_age_mean_s": round(sum(node.tf_ages) / len(node.tf_ages), 5) if node.tf_ages else None,
        "tf_age_max_s": round(max(node.tf_ages), 5) if node.tf_ages else None,
        "peak_rss_mb": max((s["rss_mb"] for s in res_samples), default=0.0),
        "avg_rss_mb": round(sum(s["rss_mb"] for s in res_samples) / len(res_samples), 2) if res_samples else 0.0,
        "peak_cpu_pct": max((s["cpu_pct"] for s in res_samples), default=0.0),
        "avg_cpu_pct": round(sum(s["cpu_pct"] for s in res_samples) / len(res_samples), 2) if res_samples else 0.0,
        "max_ros2_procs": max((s["proc_count"] for s in res_samples), default=0),
        "grant_events": node.grant_events,
        "status_samples": len(node.status_trace),
    }
    (out_dir / "metrics_summary.json").write_text(json.dumps(summary, indent=2))
    (out_dir / "trace.json").write_text(json.dumps({
        "grant_events": node.grant_events,
        "trace": node.status_trace,
        "resources": res_samples,
    }))
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
