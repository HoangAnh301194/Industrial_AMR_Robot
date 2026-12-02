#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source install/setup.bash
scenario="${1:-baseline}"
case "$scenario" in baseline) export ROS_DOMAIN_ID=71; entry=integration.py;; crossing) export ROS_DOMAIN_ID=72; entry=crossing.py;; *) exit 2;; esac
export ROS_LOCALHOST_ONLY=1
export PYTHONUNBUFFERED=1
out="$PWD/ros2_headless_results/$scenario"
mkdir -p "$out"
pids=()
cleanup() { rc=$?; if [ "$rc" != 0 ]; then for log in "$out"/*.log; do echo "===== $log ====="; tail -n 100 "$log" || true; done; fi; for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done; sleep 1; for pid in "${pids[@]}"; do kill -KILL -- "-$pid" 2>/dev/null || true; done; }
trap cleanup EXIT
map="$PWD/src/factory_delivery_amr_navigation/maps/warehouse_lite.yaml"
setsid python3 research/ros2_headless/plant.py --pgm "${map%.yaml}.pgm" --scenario "$scenario" >"$out/plant.log" 2>&1 &
pids+=($!)
for i in 1 2 3 4; do
  launch_map=false
  if [ "$i" = 1 ]; then launch_map=true; fi
  setsid ros2 launch factory_delivery_amr_navigation navigation.launch.py robot_ns:=amr_$i map:="$map" launch_map_server:=$launch_map use_sim_time:=false ground_truth_localization:=true rviz:=false >"$out/nav2_$i.log" 2>&1 &
  pids+=($!)
  if [ "$i" = 1 ]; then sleep 2; fi
done
timeout 420 python3 "research/ros2_headless/$entry" --out "$out" | tee "$out/integration.log"
