#!/usr/bin/env python3
"""Real Nav2 crossing test with conservative runtime ROS corridor grants."""
import argparse
import json
import math
from pathlib import Path
import time
import rclpy
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose,ComputePathToPose
from action_msgs.msg import GoalStatus
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from integration import Probe
import reservation as res

class Crossing(Probe):
    def __init__(self):
        super().__init__()
        self.grant_pub=self.create_publisher(String,"/headless/reservation",10)
        self.epoch=0;self.allowed=[]
        self.heartbeat=self.create_timer(.15,self.publish_grant)
        self.planners=[ActionClient(self,ComputePathToPose,f"/amr_{i+1}/compute_path_to_pose") for i in res.IDS]
        self.history=[]
    def publish_grant(self):
        m=String();m.data=json.dumps(dict(epoch=self.epoch,ids=self.allowed));self.grant_pub.publish(m)
    def grant(self,ids):
        self.epoch+=1;self.allowed=list(ids);self.publish_grant()
        self.until(lambda:self.latest is not None and self.latest["grant_epoch"]==self.epoch and self.latest["granted"]==self.allowed,5,"grant acknowledgement")
        self.assert_guard()
    def assert_guard(self):
        if self.latest and (self.latest["rejected_steps"] or self.latest["grant_errors"]):
            raise RuntimeError("guard rejected movement or reservation: "+str(self.latest))
    def pose(self,target):
        x,y,h=target;m=PoseStamped();m.header.frame_id="map";m.header.stamp=self.get_clock().now().to_msg()
        m.pose.position.x=float(x);m.pose.position.y=float(y);m.pose.orientation.z=math.sin(h/2);m.pose.orientation.w=math.cos(h/2)
        return m
    def verify_plans(self):
        self.until(lambda:all(c.server_is_ready() for c in self.planners),15,"ComputePathToPose servers")
        futures=[]
        for i,c in enumerate(self.planners):
            g=ComputePathToPose.Goal();g.goal=self.pose(res.GOALS[i]);g.use_start=False;g.planner_id="GridBased"
            futures.append(c.send_goal_async(g))
        self.until(lambda:all(f.done() for f in futures),15,"planner acceptance")
        handles=[f.result() for f in futures]
        if not all(h.accepted for h in handles):raise RuntimeError("planner goal rejected")
        results=[h.get_result_async() for h in handles]
        self.until(lambda:all(f.done() for f in results),30,"actual Nav2 paths")
        paths=[]
        for i,f in enumerate(results):
            r=f.result()
            if r.status!=GoalStatus.STATUS_SUCCEEDED:raise RuntimeError(f"planner {i+1} status {r.status}")
            points=[[p.pose.position.x,p.pose.position.y] for p in r.result.path.poses]
            if not points or any(not res.inside(i,p) for p in points):raise RuntimeError(f"planner {i+1} outside reserved corridor")
            paths.append(points)
        print("PASS: four real Nav2 planned paths inside corridors",flush=True)
        return paths
    def batch(self,ids):
        self.grant(ids)
        t=time.monotonic()
        sends=[]
        for i in ids:
            g=NavigateToPose.Goal();g.pose=self.pose(res.GOALS[i]);sends.append(self.nav_clients[i].send_goal_async(g))
        self.until(lambda:all(f.done() for f in sends),15,"batch goal acceptance")
        handles=[f.result() for f in sends]
        if not all(h.accepted for h in handles):
            for h in handles:
                if h.accepted:h.cancel_goal_async()
            self.grant([]);raise RuntimeError("batch rejected")
        futures=[h.get_result_async() for h in handles]
        try:
            def finished():
                self.assert_guard()
                return all(f.done() for f in futures)
            self.until(finished,90,"reserved batch completion")
            statuses=[f.result().status for f in futures]
            if any(s!=GoalStatus.STATUS_SUCCEEDED for s in statuses):raise RuntimeError("batch action status "+str(statuses))
            self.until(lambda:all(math.dist(self.latest["poses"][i][:2],res.GOALS[i][:2])<=.30 for i in ids),5,"batch arrival")
            self.assert_guard()
        finally:
            self.grant([])
            for h,f in zip(handles,futures):
                if not f.done():h.cancel_goal_async()
        result=dict(robots=[i+1 for i in ids],statuses=statuses,elapsed_s=time.monotonic()-t)
        self.history.append(result);print("PASS: reserved batch "+json.dumps(result),flush=True)

def main():
    p=argparse.ArgumentParser();p.add_argument("--out",required=True);a=p.parse_args()
    out=Path(a.out);out.mkdir(parents=True,exist_ok=True)
    rclpy.init();node=Crossing()
    try:
        node.ready();node.grant([])
        plans=node.verify_plans()
        (out/"planned_paths.json").write_text(json.dumps(plans))
        waiting=list(res.IDS);t=time.monotonic()
        while waiting:
            node.assert_guard()
            ids=res.choose(waiting,node.latest["poses"])
            if not ids:raise RuntimeError("reservation deadlock")
            node.batch(ids)
            waiting=[i for i in waiting if i not in ids]
        node.check(res.GOALS)
        node.assert_guard()
        if node.latest["max_moving"]<2:raise RuntimeError("no concurrent motion observed")
        if any(n<=0 for n in node.latest["active_motion"]):raise RuntimeError("robot never moved")
        report=dict(completed=4,elapsed_s=time.monotonic()-t,batches=node.history,state=node.latest,
                    errors_m=[math.dist(q[:2],g[:2]) for q,g in zip(node.latest["poses"],res.GOALS)],
                    mode="spatial corridor reservation with ROS lease, not space-time MAPF")
        (out/"crossing_report.json").write_text(json.dumps(report,indent=2));print("CROSSING_RESULT "+json.dumps(report),flush=True)
    finally:
        node.allowed=[];node.epoch+=1;node.publish_grant()
        for _ in range(3):rclpy.spin_once(node,timeout_sec=.05)
        node.destroy_node();rclpy.try_shutdown()
if __name__=="__main__":main()
