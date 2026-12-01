#!/usr/bin/env python3
"""Instantiate actual rclpy nodes to catch inherited-property conflicts before Nav2 startup."""
import json
from pathlib import Path
import tempfile
import rclpy
from rclpy.parameter import Parameter
from factory_delivery_amr_fleet.node import FleetNode
from factory_delivery_amr_fleet.swarm_bridge import Bridge
from integration import Probe

def main():
    with tempfile.TemporaryDirectory() as d:
        path=Path(d)/"manifest.json"
        path.write_text(json.dumps(dict(schema=1,frame="map",mode="serial_nav2_demo",dynamic_event_included=False,
            robots=[dict(name=f"amr_{i}",start=[float(i),0.],goal=[float(i),1.,0.]) for i in range(1,5)])))
        rclpy.init(args=["--ros-args","-p",f"manifest:={path}","-p","execute:=false"])
        try:
            for cls in (FleetNode,Bridge,Probe):
                n=cls()
                print(f"PASS: {cls.__name__} constructed using actual rclpy",flush=True)
                n.destroy_node()
        finally:rclpy.try_shutdown()
if __name__=="__main__":main()
