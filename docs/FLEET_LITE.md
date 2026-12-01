# Fleet baseline + Gazebo Lite

This additive simulation profile uses a primitive 16 x 10 m warehouse, four rack blocks, no shadows, primitive robot visuals, 180 lidar rays at 5 Hz, 20 Hz IMU and 25 Hz odometry. It retains the original robot joints/collision geometry and world name. It is not geometrically identical to the full warehouse. Never use the original map with Lite.

Build: `colcon build --symlink-install && source install/setup.bash`.

Terminal 1: `ros2 launch factory_delivery_amr_gazebo gazebo.launch.py lite:=true headless:=true multi_robot:=true`

Terminal 2: `ros2 launch factory_delivery_amr_navigation navigation.launch.py robot_ns:=amr_1 map:=$PWD/src/factory_delivery_amr_navigation/maps/warehouse_lite.yaml set_initial_pose:=true init_y:=0.8 rviz:=false`

Terminal 3: `ros2 launch factory_delivery_amr_navigation navigation.launch.py robot_ns:=amr_2 launch_map_server:=false set_initial_pose:=true init_y:=-0.8 rviz:=false`

Terminal 4: `ros2 run factory_delivery_amr_fleet fleet_manager --ros-args -p use_sim_time:=true`

Submit after both AMCL transforms and action servers are ready:

```bash
ros2 topic pub --once /fleet/task std_msgs/msg/String "{data: '{\"id\":\"job1\",\"goals\":[[-2,0,0],[4,0,0]]}'}"
ros2 topic pub --once /fleet/task std_msgs/msg/String "{data: '{\"id\":\"job2\",\"goals\":[[2,-1,0],[-4,-1,0]]}'}"
ros2 topic echo /fleet/state
```

FIFO task queue; nearest robot by Euclidean distance in global map; holds a global exclusive traffic reservation for the entire task. Only one robot receives fleet goals at a time. It is deliberately conservative, not concurrent MAPF, decentralized swarm, battery management, physical loading or guaranteed collision avoidance. Idle robots can still obstruct paths; do not send external goals or teleop while fleet runs. A failed/rejected/timed-out goal latches the fleet; verify robot stopped and inspect before restarting. Restart loses queued tasks; no persistence. Timeout uses wall time in tick; paused simulation can stop the ROS timer. No automatic recovery. GPU lidar still renders in headless mode; software rendering may remain slow.

CPU-only tests without ROS:
`PYTHONPATH=src/factory_delivery_amr_fleet python3 -m unittest discover -s src/factory_delivery_amr_fleet/test -v`
Full Gazebo/Nav2 integration and resource benchmark require a ROS 2 Humble/Fortress machine.
