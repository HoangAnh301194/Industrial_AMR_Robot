#!/usr/bin/env python3
"""4-AMR Swarm Coordinator for Warehouse Full (Gazebo 3D + real Nav2 + AMCL)."""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from lifecycle_msgs.srv import GetState
from lifecycle_msgs.msg import State
from nav2_msgs.action import NavigateToPose

# Batch 1: amr_1 (bottom-left -> bottom-center) & amr_3 (top-right -> bottom-right)
# Batch 2: amr_2 (bottom-right -> top-center-right) & amr_4 (top-left -> top-center)
GOALS = [
    (3.0, -3.5, 0.0),       # amr_1
    (3.5, 2.5, 1.5708),     # amr_2
    (7.0, -3.5, -1.5708),   # amr_3
    (-0.5, 4.0, 0.0),       # amr_4
]


class FullWarehouseSwarm(Node):
    def __init__(self):
        super().__init__("full_warehouse_swarm")
        self.lifecycle_clients = {
            "/map_server": self.create_client(GetState, "/map_server/get_state")
        }
        for i in range(1, 5):
            for n in ("amcl", "controller_server", "planner_server", "bt_navigator", "velocity_smoother"):
                self.lifecycle_clients[f"/amr_{i}/{n}"] = self.create_client(GetState, f"/amr_{i}/{n}/get_state")
        self.nav_clients = [ActionClient(self, NavigateToPose, f"/amr_{i}/navigate_to_pose") for i in range(1, 5)]

    def wait_ready(self, timeout_sec=180.0):
        t0 = time.monotonic()
        end = t0 + timeout_sec
        pending = {}
        active = set()
        next_poll = {k: 0.0 for k in self.lifecycle_clients}
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            for _ in range(16):
                rclpy.spin_once(self, timeout_sec=0.0)
            now = time.monotonic()
            for name, c in self.lifecycle_clients.items():
                if name in active:
                    continue
                if name in pending:
                    f, sent_at = pending[name]
                    if f.done():
                        del pending[name]
                        next_poll[name] = now + 0.5
                        try:
                            res = f.result()
                            if res is not None and res.current_state.id == State.PRIMARY_STATE_ACTIVE:
                                active.add(name)
                        except Exception:
                            pass
                    elif now - sent_at >= 2.0:
                        c.remove_pending_request(f)
                        del pending[name]
                        next_poll[name] = now + 0.5
                elif now >= next_poll[name] and c.service_is_ready():
                    pending[name] = (c.call_async(GetState.Request()), now)
            if len(active) == len(self.lifecycle_clients) and all(c.server_is_ready() for c in self.nav_clients):
                self.get_logger().info(f"All {len(active)} lifecycle nodes and 4 Nav2 servers ready in {now - t0:.1f}s")
                return
        missing = sorted(set(self.lifecycle_clients) - active)
        raise RuntimeError(f"Timeout waiting for Nav2/AMCL readiness: missing={missing}")

    def run_batch(self, ids, timeout_sec=120.0):
        self.get_logger().info(f"Dispatching concurrent batch: {[f'amr_{i+1}' for i in ids]}")
        sends = []
        for i in ids:
            x, y, yaw = GOALS[i]
            g = NavigateToPose.Goal()
            g.pose.header.frame_id = "map"
            g.pose.header.stamp = self.get_clock().now().to_msg()
            g.pose.pose.position.x = float(x)
            g.pose.pose.position.y = float(y)
            g.pose.pose.orientation.z = math.sin(yaw / 2.0)
            g.pose.pose.orientation.w = math.cos(yaw / 2.0)
            sends.append(self.nav_clients[i].send_goal_async(g))

        end = time.monotonic() + 20.0
        while time.monotonic() < end and not all(f.done() for f in sends):
            rclpy.spin_once(self, timeout_sec=0.05)
        handles = [f.result() for f in sends]
        if not all(h is not None and h.accepted for h in handles):
            raise RuntimeError(f"Goal rejected in batch {ids}")

        results = [h.get_result_async() for h in handles]
        end = time.monotonic() + timeout_sec
        while time.monotonic() < end and not all(f.done() for f in results):
            rclpy.spin_once(self, timeout_sec=0.05)
        if not all(f.done() for f in results):
            for h in handles:
                h.cancel_goal_async()
            raise RuntimeError(f"Batch {ids} timed out")
        statuses = [f.result().status for f in results]
        if any(s != GoalStatus.STATUS_SUCCEEDED for s in statuses):
            raise RuntimeError(f"Batch {ids} failed with statuses={statuses}")
        self.get_logger().info(f"Batch {[f'amr_{i+1}' for i in ids]} SUCCEEDED")


def main():
    rclpy.init()
    node = FullWarehouseSwarm()
    try:
        node.wait_ready()
        node.run_batch([0, 2])  # amr_1 & amr_3 concurrently
        node.run_batch([1, 3])  # amr_2 & amr_4 concurrently
        node.get_logger().info("PASS: 4-AMR Full Warehouse Swarm completed all goals!")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
