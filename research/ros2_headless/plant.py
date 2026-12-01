#!/usr/bin/env python3
"""ROS 2 four-AMR CPU plant: ideal unicycle, TF, odometry, planar ray-cast scan."""
import argparse
import json
import math
from pathlib import Path
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped,Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster,StaticTransformBroadcaster
import reservation as res

R=.56
STARTS=[(-5.,-1.25,0.),(-5.,1.25,0.),(1.,-1.25,0.),(1.,1.25,0.)]
GOALS=[(-3.5,-1.25,0.),(-3.5,1.25,0.),(2.5,-1.25,0.),(2.5,1.25,0.)]

class World:
    def __init__(self,pgm):
        tokens=[]
        for line in Path(pgm).read_text().splitlines():tokens.extend(line.split("#",1)[0].split())
        assert tokens[:4]==["P2","160","100","255"]
        self.w,self.h=160,100
        self.data=list(map(int,tokens[4:]))
    def occupied(self,x,y):
        c=math.floor((x+8)/.1);r=self.h-1-math.floor((y+5)/.1)
        return not(0<=c<self.w and 0<=r<self.h) or self.data[r*self.w+c]<250
    def clearance_ok(self,x,y):
        for i in range(-6,7):
            for j in range(-6,7):
                if math.hypot(i*.1,j*.1)<=R+.071 and self.occupied(x+i*.1,y+j*.1):
                    return False
        return True
    def ray(self,x,y,a,others):
        dx,dy=math.cos(a),math.sin(a)
        # Grid wall hit sampled at 0.1 m, other robot disks analytic.
        maximum=10.
        for ox,oy,_ in others:
            px,py=ox-x,oy-y;along=px*dx+py*dy
            perp2=px*px+py*py-along*along
            if along>0 and perp2<=R*R:
                maximum=min(maximum,max(.12,along-math.sqrt(max(0.,R*R-perp2))))
        for i in range(2,101):
            d=i*.1
            if d>=maximum:return maximum
            if self.occupied(x+d*dx,y+d*dy):return d
        return maximum

def transform(stamp,parent,child,x=0.,y=0.,yaw=0.):
    t=TransformStamped();t.header.stamp=stamp;t.header.frame_id=parent;t.child_frame_id=child
    t.transform.translation.x=float(x);t.transform.translation.y=float(y)
    t.transform.rotation.z=math.sin(yaw/2);t.transform.rotation.w=math.cos(yaw/2)
    return t

class Plant(Node):
    def __init__(self,pgm,crossing=False):
        super().__init__("four_amr_kinematic_plant")
        self.world=World(pgm);self.names=[f"amr_{i}" for i in range(1,5)]
        self.crossing=crossing
        self.q=[list(p) for p in (res.STARTS if crossing else STARTS)];self.u=[(0.,0.,0.)]*4
        self.grant_epoch=-1;self.granted=[];self.grant_at=0.;self.grant_errors=0;self.suppressed=0
        self.motion_seq=0;self.max_moving=0;self.active_motion=[0]*4
        if crossing:self.grant_sub=self.create_subscription(String,"/headless/reservation",self.on_grant,10)
        self.min_sep=math.inf;self.rejected=0;self.samples=0;self.distance=[0.]*4
        self.tf=TransformBroadcaster(self);self.static=StaticTransformBroadcaster(self)
        self.odom=[];self.scan=[];self.subs=[]
        for i,n in enumerate(self.names):
            self.odom.append(self.create_publisher(Odometry,f"/{n}/odom",10))
            self.scan.append(self.create_publisher(LaserScan,f"/{n}/scan",qos_profile_sensor_data))
            self.subs.append(self.create_subscription(Twist,f"/{n}/cmd_vel",lambda m,i=i:self.command(i,m),10))
        stamp=self.get_clock().now().to_msg()
        self.static.sendTransform([t for n in self.names for t in (
            transform(stamp,"map",f"{n}/odom"),
            transform(stamp,f"{n}/base_footprint",f"{n}/lidar_link"))])
        self.status=self.create_publisher(String,"/headless/status",10)
        self.last=time.monotonic()
        self.create_timer(.05,self.step);self.create_timer(.2,self.publish_scan)
    def on_grant(self,m):
        try:
            d=json.loads(m.data);epoch=d["epoch"];ids=d["ids"]
            if type(epoch) is not int or not isinstance(ids,list) or any(type(i) is not int for i in ids):raise ValueError("bad grant")
            if epoch<self.grant_epoch:return
            if epoch==self.grant_epoch and ids!=self.granted:raise ValueError("changed grant in epoch")
            if not res.grant_valid(ids,self.q):raise ValueError("unsafe grant")
            if epoch>self.grant_epoch:
                self.u=[(0.,0.,0.)]*4
                self.grant_epoch=epoch;self.granted=ids[:]
            self.grant_at=time.monotonic()
        except (ValueError,KeyError,TypeError):
            self.grant_errors+=1;self.granted=[];self.grant_at=0.
    def command(self,i,m):
        v,w=m.linear.x,m.angular.z
        if not math.isfinite(v) or not math.isfinite(w):
            self.rejected+=1;return
        if self.crossing and (i not in self.granted or time.monotonic()-self.grant_at>1.):
            if abs(v)>1e-6 or abs(w)>1e-6:self.suppressed+=1
            self.u[i]=(0.,0.,0.);return
        self.u[i]=(max(-.65,min(.65,v)),max(-1.2,min(1.2,w)),time.monotonic())
    def step(self):
        now=time.monotonic();dt=min(.1,max(0.,now-self.last));self.last=now
        qs=[];commands=[]
        for i,(q,(v,w,t)) in enumerate(zip(self.q,self.u)):
            if now-t>.5 or (self.crossing and (i not in self.granted or now-self.grant_at>1.)):v=w=0.
            x,y,h=q
            if abs(w)>1e-9:
                x+=v/w*(math.sin(h+w*dt)-math.sin(h));y+=v/w*(math.cos(h)-math.cos(h+w*dt))
            else:x+=v*dt*math.cos(h);y+=v*dt*math.sin(h)
            qs.append([x,y,math.atan2(math.sin(h+w*dt),math.cos(h+w*dt))]);commands.append((v,w))
        # Test guard: reject the entire step, count it and fail the integration test.
        sep=min(math.dist(qs[i][:2],qs[j][:2]) for i in range(4) for j in range(i+1,4))
        if sep<1.2 or not all(self.world.clearance_ok(*q[:2]) for q in qs) or (self.crossing and not all(res.inside(i,q) for i,q in enumerate(qs))):
            self.rejected+=1;qs=[q[:] for q in self.q];commands=[(0.,0.)]*4
        for i,q in enumerate(qs):self.distance[i]+=math.dist(q[:2],self.q[i][:2])
        self.q=qs;self.samples+=1
        moving=[int(abs(v)>1e-4 or abs(w)>1e-4) for v,w in commands]
        self.max_moving=max(self.max_moving,sum(moving))
        self.active_motion=[a+b for a,b in zip(self.active_motion,moving)]
        self.min_sep=min(self.min_sep,min(math.dist(qs[i][:2],qs[j][:2]) for i in range(4) for j in range(i+1,4)))
        stamp=self.get_clock().now().to_msg()
        self.tf.sendTransform([transform(stamp,f"{n}/odom",f"{n}/base_footprint",*q) for n,q in zip(self.names,qs)])
        for i,(n,q) in enumerate(zip(self.names,qs)):
            m=Odometry();m.header.stamp=stamp;m.header.frame_id=f"{n}/odom";m.child_frame_id=f"{n}/base_footprint"
            m.pose.pose.position.x=q[0];m.pose.pose.position.y=q[1]
            m.pose.pose.orientation.z=math.sin(q[2]/2);m.pose.pose.orientation.w=math.cos(q[2]/2)
            m.twist.twist.linear.x=commands[i][0];m.twist.twist.angular.z=commands[i][1]
            self.odom[i].publish(m)
        m=String();m.data=json.dumps(dict(poses=self.q,distance_m=self.distance,min_separation_m=self.min_sep,rejected_steps=self.rejected,samples=self.samples,grant_epoch=self.grant_epoch,granted=self.granted,grant_errors=self.grant_errors,suppressed_commands=self.suppressed,max_moving=self.max_moving,active_motion=self.active_motion))
        self.status.publish(m)
    def publish_scan(self):
        stamp=self.get_clock().now().to_msg()
        for i,(n,q) in enumerate(zip(self.names,self.q)):
            m=LaserScan();m.header.stamp=stamp;m.header.frame_id=f"{n}/lidar_link"
            m.angle_min=-math.pi;m.angle_increment=2*math.pi/180;m.angle_max=m.angle_min+179*m.angle_increment
            m.range_min=.12;m.range_max=10.;m.scan_time=.2
            others=[p for j,p in enumerate(self.q) if j!=i]
            m.ranges=[self.world.ray(q[0],q[1],q[2]+m.angle_min+k*m.angle_increment,others) for k in range(180)]
            self.scan[i].publish(m)

def main():
    p=argparse.ArgumentParser();p.add_argument("--pgm",required=True);p.add_argument("--scenario",choices=["baseline","crossing"],default="baseline");a=p.parse_args()
    rclpy.init();node=Plant(a.pgm,a.scenario=="crossing")
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.try_shutdown()
if __name__=="__main__":main()
