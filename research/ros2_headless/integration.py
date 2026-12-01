#!/usr/bin/env python3
"""Exercise real Nav2 action servers with an ideal ROS 2 2D plant."""
import argparse
import json
import math
from pathlib import Path
import subprocess
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String
from plant import STARTS,GOALS

class Probe(Node):
    def __init__(self):
        super().__init__("headless_probe")
        self.latest=None
        self.sub=self.create_subscription(String,"/headless/status",self.on_state,10)
        self.nav_clients=[ActionClient(self,NavigateToPose,f"/amr_{i}/navigate_to_pose") for i in range(1,5)]
    def on_state(self,m):self.latest=json.loads(m.data)
    def until(self,predicate,seconds,label):
        end=time.monotonic()+seconds
        while time.monotonic()<end and rclpy.ok():
            rclpy.spin_once(self,timeout_sec=.1)
            if predicate():return
        raise RuntimeError("timeout: "+label)
    def ready(self):
        self.until(lambda:self.latest is not None and all(c.server_is_ready() for c in self.nav_clients),90,"Nav2 servers/plant")
        # Action availability alone can precede lifecycle activation.
        end=time.monotonic()+10
        while time.monotonic()<end:rclpy.spin_once(self,timeout_sec=.1)
    def simultaneous(self,targets):
        sends=[]
        for c,(x,y,h) in zip(self.nav_clients,targets):
            g=NavigateToPose.Goal();g.pose.header.frame_id="map";g.pose.header.stamp=self.get_clock().now().to_msg()
            g.pose.pose.position.x=float(x);g.pose.pose.position.y=float(y);g.pose.pose.orientation.z=math.sin(h/2);g.pose.pose.orientation.w=math.cos(h/2)
            sends.append(c.send_goal_async(g))
        self.until(lambda:all(f.done() for f in sends),15,"goal acceptance")
        handles=[f.result() for f in sends]
        if not all(h.accepted for h in handles):raise RuntimeError("goal rejected")
        results=[h.get_result_async() for h in handles]
        try:self.until(lambda:all(f.done() for f in results),120,"goal completion")
        except Exception:
            for h in handles:h.cancel_goal_async()
            raise
        statuses=[f.result().status for f in results]
        if statuses!=[GoalStatus.STATUS_SUCCEEDED]*4:raise RuntimeError("Nav2 results: "+str(statuses))
        return statuses
    def check(self,targets):
        self.until(lambda:self.latest is not None and all(math.dist(q[:2],g[:2])<=.30 for q,g in zip(self.latest["poses"],targets)),5,"goal poses")
        if self.latest["rejected_steps"]:raise RuntimeError("plant guard activated: "+str(self.latest))
        return dict(self.latest)

def main():
    p=argparse.ArgumentParser();p.add_argument("--out",required=True);a=p.parse_args();out=Path(a.out);out.mkdir(parents=True,exist_ok=True)
    manifest=dict(schema=1,frame="map",mode="serial_nav2_demo",dynamic_event_included=False,
                  robots=[dict(name=f"amr_{i+1}",start=list(s[:2]),goal=list(g)) for i,(s,g) in enumerate(zip(STARTS,GOALS))])
    f=out/"manifest.json";f.write_text(json.dumps(manifest))
    rclpy.init();node=Probe();proc=None
    try:
        node.ready()
        with (out/"bridge.log").open("w") as log:
            proc=subprocess.Popen(["ros2","run","factory_delivery_amr_fleet","swarm_nav2_bridge","--ros-args","-p",f"manifest:={f.resolve()}","-p","execute:=true"],stdout=log,stderr=subprocess.STDOUT)
            node.until(lambda:proc.poll() is not None,150,"serial bridge")
            if proc.returncode!=0:raise RuntimeError("bridge exit "+str(proc.returncode))
        serial=node.check(GOALS)
        statuses=node.simultaneous(STARTS)
        concurrent=node.check(STARTS)
        report=dict(serial=serial,concurrent=concurrent,concurrent_action_statuses=statuses,
                    note="Real ROS 2/Nav2 on ideal plant; disjoint-lane smoke test, not reservation-enforced concurrent swarm")
        (out/"report.json").write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)
    finally:
        if proc and proc.poll() is None:proc.terminate()
        node.destroy_node();rclpy.try_shutdown()
if __name__=="__main__":main()
