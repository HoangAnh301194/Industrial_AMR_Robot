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
from lifecycle_msgs.srv import GetState
from lifecycle_msgs.msg import State
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String
from plant import STARTS,GOALS

class Probe(Node):
    def __init__(self):
        super().__init__("headless_probe")
        self.latest=None
        self.sub=self.create_subscription(String,"/headless/status",self.on_state,10)
        self.lifecycle_clients={f"/amr_{i}/{n}":self.create_client(GetState,f"/amr_{i}/{n}/get_state") for i in range(1,5) for n in ("controller_server","planner_server","bt_navigator","velocity_smoother")}
        self.lifecycle_clients["/map_server"]=self.create_client(GetState,"/map_server/get_state")
        self.nav_clients=[ActionClient(self,NavigateToPose,f"/amr_{i}/navigate_to_pose") for i in range(1,5)]
    def on_state(self,m):self.latest=json.loads(m.data)
    def until(self,predicate,seconds,label):
        end=time.monotonic()+seconds
        while time.monotonic()<end and rclpy.ok():
            rclpy.spin_once(self,timeout_sec=.05)
            for _ in range(16):
                rclpy.spin_once(self,timeout_sec=0.0)
            if predicate():return
        raise RuntimeError("timeout: "+label)
    def ready(self, timeout_sec=100.0, req_timeout_sec=2.0, poll_interval_sec=0.5, max_retries_per_node=60):
        t0=time.monotonic()
        end=t0+timeout_sec
        pending={}
        active=set()
        next_poll={name:0.0 for name in self.lifecycle_clients}
        attempts={name:0 for name in self.lifecycle_clients}
        timeouts={name:0 for name in self.lifecycle_clients}
        while time.monotonic()<end:
            rclpy.spin_once(self,timeout_sec=.05)
            for _ in range(16):
                rclpy.spin_once(self,timeout_sec=0.0)
            now=time.monotonic()
            for name,c in self.lifecycle_clients.items():
                if name in active:continue
                if name in pending:
                    f,sent_at=pending[name]
                    if f.done():
                        del pending[name]
                        next_poll[name]=now+poll_interval_sec
                        try:
                            res=f.result()
                            if res is not None and res.current_state.id==State.PRIMARY_STATE_ACTIVE:
                                active.add(name)
                        except Exception:
                            pass
                    elif now-sent_at>=req_timeout_sec:
                        c.remove_pending_request(f)
                        del pending[name]
                        timeouts[name]+=1
                        next_poll[name]=now+poll_interval_sec
                elif now>=next_poll[name] and attempts[name]<max_retries_per_node and c.service_is_ready():
                    attempts[name]+=1
                    pending[name]=(c.call_async(GetState.Request()),now)
            if len(active)==len(self.lifecycle_clients) and self.latest is not None and all(c.server_is_ready() for c in self.nav_clients):
                self.readiness_stats=dict(elapsed_s=time.monotonic()-t0,timeouts={k:v for k,v in timeouts.items() if v},attempts=dict(attempts))
                print(f"PASS: all {len(self.lifecycle_clients)} checked lifecycle nodes active in {self.readiness_stats['elapsed_s']:.2f}s (timeouts={self.readiness_stats['timeouts']}); plant and four action servers ready",flush=True)
                return
        missing=sorted(set(self.lifecycle_clients)-active)
        raise RuntimeError(f"Nav2 readiness timeout: inactive={missing}, plant={self.latest is not None}, actions={[c.server_is_ready() for c in self.nav_clients]}, timeouts={timeouts}")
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
        print("PASS: serial bridge reached four goals",json.dumps(serial),flush=True)
        statuses=node.simultaneous(STARTS)
        concurrent=node.check(STARTS)
        print("PASS: concurrent Nav2 return goals",flush=True)
        report=dict(serial=serial,concurrent=concurrent,concurrent_action_statuses=statuses,
                    note="Real ROS 2/Nav2 on ideal plant; disjoint-lane smoke test, not reservation-enforced concurrent swarm")
        (out/"report.json").write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)
    finally:
        if proc and proc.poll() is None:proc.terminate()
        node.destroy_node();rclpy.try_shutdown()
if __name__=="__main__":main()
