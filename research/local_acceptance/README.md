# Local Acceptance Package — Industrial AMR Swarm (ROS 2 Humble)

Thư mục này chứa toàn bộ kết quả kiểm thử, log thực tế, dữ liệu benchmark, kịch bản tiêm lỗi và giao diện trực quan hóa 2D cho đợt nghiệm thu trên máy local.

## Cấu trúc thư mục
- [ACCEPTANCE_REPORT.md](ACCEPTANCE_REPORT.md) — Báo cáo nghiệm thu tổng hợp (AT01–AT10, F1–F8, Benchmark).
- [ENVIRONMENT.md](ENVIRONMENT.md) — Thông số phần cứng, Ubuntu, ROS 2 Humble, Nav2.
- [ISSUE_TRACKER.md](ISSUE_TRACKER.md) — Các lỗi phát hiện thực tế và nguyên nhân gốc.
- [CHANGELOG.md](CHANGELOG.md) — Danh sách file và thay đổi đã áp dụng.
- [benchmark.csv](benchmark.csv) & [acceptance_results.json](acceptance_results.json) — Số liệu đo thực tế.
- [visualization/index.html](visualization/index.html) — Giao diện HTML5 Canvas 2D phát lại dữ liệu thực.
- `logs/` — Toàn bộ log chạy Baseline, 5x Crossing liên tiếp, Fault Injection, ROS 2 CLI check.
- `plots/` — Biểu đồ SVG tổng hợp từ dữ liệu đo.

## Hướng dẫn tái lập toàn bộ thí nghiệm

```bash
# 1. Build workspace
source /opt/ros/humble/setup.bash
colcon build --symlink-install --parallel-workers 2 \
  --packages-select factory_delivery_amr_description factory_delivery_amr_gazebo factory_delivery_amr_navigation factory_delivery_amr_fleet
source install/setup.bash

# 2. Regression tests + preflight
PYTHONPATH=src/factory_delivery_amr_fleet python3 -m unittest discover -s src/factory_delivery_amr_fleet/test -v
python3 -m unittest discover -s research/cpu_2d_sim -p 'test_*.py' -v
python3 -m unittest discover -s research/ros2_headless -p 'test_reservation.py' -v
python3 research/ros2_headless/preflight.py

# 3. ROS 2 Nav2 Baseline & Crossing
bash research/ros2_headless/run_ci.sh
bash research/ros2_headless/run_ci.sh crossing

# 4. Fault Injection (8 kịch bản F1-F8)
ROS_DOMAIN_ID=73 ROS_LOCALHOST_ONLY=1 python3 research/local_acceptance/run_fault_injection.py

# 5. Mở trực quan hóa 2D (chạy HTTP server cục bộ để tự động load JSON)
cd research/local_acceptance/visualization && python3 -m http.server 8080
```
