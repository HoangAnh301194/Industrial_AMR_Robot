#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source install/setup.bash

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-74}"
export ROS_LOCALHOST_ONLY=1
HEADLESS="${HEADLESS:-false}"
RVIZ="${RVIZ:-false}"
MAP="$PWD/src/factory_delivery_amr_navigation/maps/warehouse_map.yaml"
OUT="$PWD/ros2_full_swarm_logs"
mkdir -p "$OUT"
pids=()

cleanup() {
  for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  sleep 1
  for pid in "${pids[@]}"; do kill -KILL -- "-$pid" 2>/dev/null || true; done
}
trap cleanup EXIT

echo "=== 1. Launching Gazebo Full (4 AMRs, headless=$HEADLESS) ==="
setsid ros2 launch factory_delivery_amr_gazebo gazebo.launch.py four_robots:=true headless:=$HEADLESS >"$OUT/gazebo.log" 2>&1 &
pids+=($!)
sleep 12

echo "=== 2. Launching 4 Nav2 Stacks on warehouse_map.yaml ==="
STARTS_X=(-4.5 5.5 5.5 -4.5)
STARTS_Y=(-3.5 -3.5 3.5 4.0)
STARTS_YAW=(0.0 3.14159 3.14159 0.0)

for i in 1 2 3 4; do
  idx=$((i - 1))
  launch_map=false
  use_rviz=false
  if [ "$i" = 1 ]; then
    launch_map=true
    use_rviz="$RVIZ"
  fi
  setsid ros2 launch factory_delivery_amr_navigation navigation.launch.py \
    robot_ns:=amr_$i \
    map:="$MAP" \
    launch_map_server:=$launch_map \
    use_sim_time:=true \
    set_initial_pose:=true \
    init_x:="${STARTS_X[$idx]}" \
    init_y:="${STARTS_Y[$idx]}" \
    init_yaw:="${STARTS_YAW[$idx]}" \
    rviz:=$use_rviz >"$OUT/nav2_$i.log" 2>&1 &
  pids+=($!)
  if [ "$i" = 1 ]; then sleep 2; fi
done

echo "=== 3. Running 4-AMR Full Warehouse Swarm Coordinator ==="
python3 research/warehouse_full_swarm/warehouse_full_swarm.py | tee "$OUT/swarm.log"
