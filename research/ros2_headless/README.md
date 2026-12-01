# ROS 2 Humble CPU-only integration
The actual repository Nav2 launch starts four namespaced stacks with a shared map and ideal map-to-odom localization. The plant consumes Twist, integrates differential-drive poses, publishes Odometry, TF and 180-ray LaserScan. No Gazebo or graphics. Map-to-odom identity replaces AMCL; SLAM and localization are not tested. No dynamics. Real-time wall clock. The integration test first runs the existing serial bridge on four independent goals, then four simultaneous NavigateToPose actions in disjoint lanes. Plant refuses a step that violates 1.2 m separation or conservative static clearance; any guard activation fails the test. The guard is a simulation assertion, not a real safety controller. Concurrent smoke test does not enforce reservation schedules or transfer P2P protocol to Nav2. The plant's ray casting is coarse and ideal. 
Run on Ubuntu 22.04 / ROS Humble with Nav2 installed, from repository root, after colcon build:
```bash
bash research/ros2_headless/run_ci.sh
```
CI uses ros:humble-ros-base and installs real Nav2 binaries. Inspect report.json, plant.log, bridge.log and nav2_*.log. The script exits nonzero on action failure, missing servers, pose mismatch, guard activation, or timeout. 

## Crossing reservation integration
```bash
bash research/ros2_headless/run_ci.sh crossing
```
Four routes cross in the warehouse center. Two compatible parallel corridors can be granted simultaneously, perpendicular corridors cannot. A centralized deterministic maximum-compatible-batch scheduler holds spatial reservations until Nav2 actions finish, checks stationary peer positions, and verifies real ComputePathToPose results lie within the 0.40 m corridor. Actual NavigateToPose may replan; the simulated plant rejects any movement outside its corridor and disables ungranted commands or expired leases (1 s). ROS String grants carry monotonically increasing epochs, are refreshed at 0.15 s, and acknowledged via plant status. This is a conservative runtime spatial reservation layer, NOT integration of the existing space-time A* / decentralized peer consensus. No real safety guarantee, no dynamics, localization ground truth. Test demands all four actual Nav2 goals succeed, no guard rejection, at least two simultaneously moving robots and positive motion for each. Logs/artifacts are separated into baseline and crossing directories. Fixed corridors are a test-specific configuration, not generic fleet traffic control.
