"""Fleet coordinator using namespaced NavigateToPose action clients."""
import json
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.time import Time
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException
from .core import Fleet, parse_task

class FleetNode(Node):
    def __init__(self):
        super().__init__("fleet_manager")
        robots = self.declare_parameter("robots", ["amr_1","amr_2"]).value
        self.fleet = Fleet(robots)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.nav_clients = {r: ActionClient(self, NavigateToPose, f"/{r}/navigate_to_pose") for r in robots}
        self.create_subscription(String, "/fleet/task", self.submit, 10)
        self.state = self.create_publisher(String, "/fleet/state", 10)
        self.create_timer(0.5, self.tick)
        self.deadline = None
        self.goal_handle = None
        self.timeout = float(self.declare_parameter("goal_timeout_wall_sec", 180.0).value)

    def submit(self, msg):
        try:
            self.fleet.submit(parse_task(json.loads(msg.data)))
        except (ValueError, TypeError, OverflowError) as exc:
            self.get_logger().warning(str(exc))

    def poses(self):
        poses = {}
        now = self.get_clock().now().nanoseconds
        for robot in self.fleet.robots:
            try:
                tf = self.tf.lookup_transform("map", f"{robot}/base_footprint", Time())
                stamp = Time.from_msg(tf.header.stamp).nanoseconds
                if abs(now-stamp) > 3_000_000_000:
                    continue
                p = tf.transform.translation
                if math.isfinite(p.x) and math.isfinite(p.y):
                    poses[robot] = (p.x,p.y)
            except TransformException:
                pass
        return poses

    def tick(self):
        f = self.fleet
        if self.deadline is not None and time.monotonic() > self.deadline and not f.blocked:
            self.fail("action timeout; reservation retained")
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()
        if not f.active and not f.blocked and all(c.server_is_ready() for c in self.nav_clients.values()):
            nxt = f.dispatch(self.poses())
            if nxt:
                self.send(*nxt)
        msg = String()
        msg.data = json.dumps(dict(queue=[t.id for t in f.queue], active=f.active[1].id if f.active else None,
                                   robot=f.active[0] if f.active else None, goal_index=f.index,
                                   completed=f.completed, failed=f.failed, blocked=f.blocked))
        self.state.publish(msg)

    def fail(self, reason):
        self.get_logger().error(reason)
        if not self.fleet.blocked and self.fleet.active:
            self.fleet.finish_goal(False)
        self.deadline = None

    def send(self, robot, goal):
        if self.fleet.blocked:
            return
        x,y,yaw = goal
        msg = NavigateToPose.Goal()
        msg.pose.header.frame_id = "map"
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = math.sin(yaw/2)
        msg.pose.pose.orientation.w = math.cos(yaw/2)
        self.goal_handle = None
        self.deadline = time.monotonic()+self.timeout
        try:
            self.nav_clients[robot].send_goal_async(msg).add_done_callback(self.accepted)
        except Exception as exc:
            self.fail(str(exc))

    def accepted(self, future):
        try:
            self.goal_handle = future.result()
            if not self.goal_handle.accepted:
                self.fail("goal rejected")
                return
            if self.fleet.blocked:
                self.goal_handle.cancel_goal_async()
                return
            self.goal_handle.get_result_async().add_done_callback(self.result)
        except Exception as exc:
            self.fail(str(exc))

    def result(self, future):
        if self.fleet.blocked:
            return
        try:
            status = future.result().status
            self.deadline = None
            self.goal_handle = None
            if status != GoalStatus.STATUS_SUCCEEDED:
                self.fail(f"goal failed: {status}")
                return
            nxt = self.fleet.finish_goal(True)
            if nxt:
                self.send(*nxt)
        except Exception as exc:
            self.fail(str(exc))

def main():
    rclpy.init()
    node = FleetNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
