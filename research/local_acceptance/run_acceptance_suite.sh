#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source install/setup.bash

ROOT="$PWD"
ACC="$ROOT/research/local_acceptance"
mkdir -p "$ACC/logs" "$ACC/plots" "$ACC/visualization"

echo "=== [1/2] BASELINE RUN WITH TELEMETRY ==="
rm -f /tmp/acc_stop_baseline
(
  export ROS_DOMAIN_ID=71
  export ROS_LOCALHOST_ONLY=1
  python3 "$ACC/collect_ros_metrics.py" --out "$ACC/logs/baseline_metrics" --duration 240 --stop-file /tmp/acc_stop_baseline || true
) &
MON_PID=$!

t_start=$(date +%s.%N)
bash research/ros2_headless/run_ci.sh baseline 2>&1 | tee "$ACC/logs/baseline_run.log"
t_end=$(date +%s.%N)
touch /tmp/acc_stop_baseline
wait $MON_PID || true
cp ros2_headless_results/baseline/report.json "$ACC/logs/baseline_report.json"
python3 -c "print('BASELINE_WALL_S=' + str(round($t_end - $t_start, 3)))" >> "$ACC/logs/wall_times.txt"

echo "=== [2/2] 5 CONSECUTIVE CROSSING RUNS ==="
for run in 1 2 3 4 5; do
  echo "--- Crossing run $run/5 ---"
  if [ "$run" = "1" ]; then
    rm -f /tmp/acc_stop_crossing
    (
      export ROS_DOMAIN_ID=72
      export ROS_LOCALHOST_ONLY=1
      python3 "$ACC/collect_ros_metrics.py" --out "$ACC/logs/crossing_metrics" --duration 240 --stop-file /tmp/acc_stop_crossing
    ) &
    CMON_PID=$!
  fi
  t_s=$(date +%s.%N)
  bash research/ros2_headless/run_ci.sh crossing 2>&1 | tee "$ACC/logs/crossing_run_${run}.log"
  t_e=$(date +%s.%N)
  if [ "$run" = "1" ]; then
    touch /tmp/acc_stop_crossing
    wait $CMON_PID || true
    cp ros2_headless_results/crossing/planned_paths.json "$ACC/visualization/planned_paths.json"
    cp "$ACC/logs/crossing_metrics/trace.json" "$ACC/visualization/crossing_trace.json"
  fi
  cp ros2_headless_results/crossing/crossing_report.json "$ACC/logs/crossing_report_${run}.json"
  python3 -c "print('CROSSING_${run}_WALL_S=' + str(round($t_e - $t_s, 3)))" >> "$ACC/logs/wall_times.txt"
done

echo "=== ACCEPTANCE SUITE COMPLETE ==="
