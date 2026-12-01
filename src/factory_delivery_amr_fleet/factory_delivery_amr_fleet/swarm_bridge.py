"""Serial Nav2 adapter for a four-AMR assignment manifest.
Dry run by default. Never claims to enforce space-time reservations via Nav2.
"""
import json
import math
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.time import Time
from tf2_ros import Buffer,TransformListener,TransformException
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from .manifest import validate_manifest

class Bridge(Node):
    def __init__(self):
        super().__init__("swarm_nav2_bridge")
        path=self.declare_parameter("manifest","").value
        self.execute=self.declare_parameter("execute",False).value
        self.jobs=validate_manifest(json.loads(Path(path).read_text()))
        self.nav_clients={r["name"]:ActionClient(self,NavigateToPose,f'/{r["name"]}/navigate_to_pose') for r in self.jobs}
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.index=0;self.goal_handle=None;self.pending=False;self.failed=False;self.deadline=None;self.finished=False
        self.dispatch_timer=self.create_timer(.25,self.tick)
        self.get_logger().info("Serial demo only; no concurrent Nav2 reservations. Dry run="+str(not self.execute))
        if not self.execute:
            self.get_logger().info(json.dumps(self.jobs))
            self.finished=True

    def fail(self,reason):
        self.failed=True;self.get_logger().error(reason)
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()

    def tick(self):
        if self.failed or self.finished: return
        if self.pending:
            if time.monotonic()>self.deadline: self.fail("Nav2 timeout; cancel requested")
            return
        if self.index==len(self.jobs):
            self.finished=True;self.get_logger().info("Serial assignment finished");return
        # Initial validation for every robot; thereafter verify next robot still at its start.
        checks=self.jobs if self.index==0 else [self.jobs[self.index]]
        for r in checks:
            try:
                tf=self.buffer.lookup_transform("map",r["name"]+"/base_footprint",Time())
                age=abs(self.get_clock().now().nanoseconds-Time.from_msg(tf.header.stamp).nanoseconds)
                if age>3_000_000_000: return
                p=tf.transform.translation
                if not all(math.isfinite(v) for v in (p.x,p.y)) or math.hypot(p.x-r["start"][0],p.y-r["start"][1])>.25:
                    self.fail("Start pose mismatch: "+r["name"]);return
            except TransformException:
                return
        if not all(c.server_is_ready() for c in self.nav_clients.values()): return
        r=self.jobs[self.index];x,y,yaw=r["goal"]
        goal=NavigateToPose.Goal();goal.pose.header.frame_id="map"
        goal.pose.header.stamp=self.get_clock().now().to_msg()
        goal.pose.pose.position.x=float(x);goal.pose.pose.position.y=float(y)
        goal.pose.pose.orientation.z=math.sin(yaw/2);goal.pose.pose.orientation.w=math.cos(yaw/2)
        self.pending=True;self.deadline=time.monotonic()+180.
        self.get_logger().info(f'Sending goal to {r["name"]}: ({x}, {y}, {yaw})')
        try:
            self.nav_clients[r["name"]].send_goal_async(goal).add_done_callback(self.accepted)
        except Exception as e:
            self.fail(str(e))

    def accepted(self,f):
        try:
            self.goal_handle=f.result()
            if not self.goal_handle.accepted: self.fail("Goal rejected");return
            if self.failed:
                self.goal_handle.cancel_goal_async();return
            self.goal_handle.get_result_async().add_done_callback(self.result)
        except Exception as e: self.fail(str(e))

    def result(self,f):
        if self.failed:return
        try:
            if f.result().status!=GoalStatus.STATUS_SUCCEEDED:
                self.fail("Goal did not succeed");return
            self.get_logger().info(f"SUCCEEDED: {self.jobs[self.index]['name']}")
            self.goal_handle=None;self.pending=False;self.index+=1
        except Exception as e:self.fail(str(e))

def main():
    rclpy.init();node=None
    try:
        node=Bridge()
        while rclpy.ok() and (not node.finished) and (not node.failed or node.pending):
            # After failure exit only via operator Ctrl+C; retain process for late goal cancellation.
            rclpy.spin_once(node,timeout_sec=.2)
    except KeyboardInterrupt:
        if node and node.goal_handle is not None:
            node.goal_handle.cancel_goal_async()
            for _ in range(5):rclpy.spin_once(node,timeout_sec=.1)
    finally:
        if node:node.destroy_node()
        rclpy.try_shutdown()
    if node and node.failed:
        raise SystemExit(1)
