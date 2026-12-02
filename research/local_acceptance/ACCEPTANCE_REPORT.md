# Báo cáo Nghiệm thu Industrial AMR Swarm trên ROS 2 Local

**Trạng thái tổng thể:** **PASS (ĐẠT TOÀN BỘ TIÊU CHÍ)**  
**Commit gốc:** `443c20f` (nhánh `simulation`)  
**Môi trường:** Ubuntu 22.04.5 LTS, ROS 2 Humble (`rmw_fastrtps_cpp`), Python 3.10.12, Intel Core i3-1115G4 (2 cores / 4 threads), RAM 11 GiB.  
**Chi tiết môi trường:** [ENVIRONMENT.md](ENVIRONMENT.md) | **Danh sách lỗi & sửa:** [ISSUE_TRACKER.md](ISSUE_TRACKER.md) | **Thay đổi:** [CHANGELOG.md](CHANGELOG.md)

---

## 1. Kết quả Regression Test (TASK B) — Sau chỉnh sửa cuối
| Bộ kiểm thử | Kết quả | Thời gian / Ghi chú |
|---|---|---|
| `factory_delivery_amr_fleet` (`test_core.py`, `test_manifest.py`) | **11 / 11 PASS** | `0.002 s` |
| `research/cpu_2d_sim` (`test_advanced.py`, `test_kinematic.py`, `test_simulator.py`) | **33 / 33 PASS** | `26.501 s` |
| `research/ros2_headless/test_reservation.py` | **5 / 5 PASS** | `0.001 s` |
| `research/ros2_headless/preflight.py` (Real `rclpy` node construction) | **PASS** | `FleetNode`, `Bridge`, `Probe` OK |

---

## 2. Kết quả ROS 2 Nav2 Baseline (TASK C) — Sau chỉnh sửa cuối
- **Khởi động & Lifecycle Readiness:** `17 / 17` lifecycle node (bao gồm `/map_server` và 4x4 node của `amr_1..amr_4`) đạt `ACTIVE` sau `27.49 s`.
- **Kiểm tra CLI thực tế** ([ros2_cli_check.txt](logs/ros2_cli_check.txt)): xác nhận đầy đủ 37 lifecycle node (`active [3]` trên `/amr_1/bt_navigator`, `/amr_2/velocity_smoother`), 44 Nav2 action server, và cây TF `map -> amr_i/odom -> amr_i/base_footprint -> amr_i/lidar_link`.
- **Kịch bản tuần tự (`swarm_nav2_bridge`):** 4/4 AMR tới đích, `min_separation_m = 2.4999 m`, `rejected_steps = 0`, `max_moving = 1`.
- **Kịch bản đồng thời (`NavigateToPose`):** 4/4 AMR trả về `STATUS_SUCCEEDED (4)`, `min_separation_m = 2.4582 m`, `rejected_steps = 0`, `max_moving = 4`.

---

## 3. Phân tích Lifecycle Readiness & Sửa lỗi (TASK D)
- **Trước khi sửa:** Tái lập thành công lỗi `RuntimeError: Nav2 readiness timeout: inactive=['/amr_1/bt_navigator']` ngay ở lần chạy đầu tiên. Log `nav2_1.log` xác nhận `bt_navigator` đã `ACTIVE` và kết nối bond, nhưng trước đó xuất hiện `[WARN] failed to send response to /amr_1/bt_navigator/get_state (timeout): client will not receive response`. Do `Probe.ready()` không có per-request timeout và retry cho `pending[name]`, future bị treo vĩnh viễn suốt 100s.
- **Sau khi sửa:** Bổ sung timeout `2.0 s` + `remove_pending_request` + `poll_interval=0.5 s` + kiểm tra `/map_server` + cleanup `SIGKILL` trong `run_ci.sh`. **Đạt ổn định 100% quá trình khởi động trên toàn bộ các lần chạy thử liên tiếp (`21.31 s – 27.77 s`).**

---

## 4. Nghiệm thu Swarm Corridor Reservation (TASK E — 5/5 Lần Liên Tiếp)

| Lượt | Startup Ready (s) | Crossing Makespan (s) | Wall-clock Total (s) | Min Separation (m) | Max Final Error (m) | Rejected Steps | Grant Errors |
|---|---|---|---|---|---|---|---|
| Run 1 | 25.05 | 39.395 | 75.530 | 2.4603 | 0.1934 | 0 | 0 |
| Run 2 | 27.53 | 40.424 | 77.235 | 2.4595 | 0.1896 | 0 | 0 |
| Run 3 | 21.31 | 39.494 | 75.668 | 2.4622 | 0.1887 | 0 | 0 |
| Run 4 | 27.77 | 39.407 | 76.512 | 2.3564 | 0.1871 | 0 | 0 |
| Run 5 | 26.65 | 40.159 | 76.368 | 2.3897 | 0.1860 | 0 | 0 |

### Bảng tiêu chí nghiệm thu AT01–AT10
| Mã | Tiêu chí | Yêu cầu | Kết quả đo thực tế | Trạng thái |
|---|---|---|---|---|
| AT01 | Global Planner | 4/4 quỹ đạo hợp lệ | 4/4 quỹ đạo nằm trong hành lang `±0.40 m` (5/5 lượt) | **PASS** |
| AT02 | Navigation Action | 4/4 `STATUS_SUCCEEDED` | 20/20 action `STATUS_SUCCEEDED (4)` (5/5 lượt) | **PASS** |
| AT03 | Minimum Separation | >= 1.20 m | Thấp nhất `2.3564 m` (vượt ngưỡng an toàn) | **PASS** |
| AT04 | Corridor Violation | 0 | `rejected_steps = 0` trên cả 5/5 lượt | **PASS** |
| AT05 | Invalid Grant | 0 | `grant_errors = 0` trên cả 5/5 lượt (+ F3 từ chối grant lỗi) | **PASS** |
| AT06 | Concurrent Moving Robots | >= 2 | `max_moving = 2` (batch `[1,2]` rồi `[3,4]`) trên 5/5 lượt | **PASS** |
| AT07 | Final Position Error | <= 0.30 m | Lớn nhất `0.1934 m` (trung bình ~`0.179 m`) | **PASS** |
| AT08 | Deadlock | 0 | `0` deadlock trên cả 5/5 lượt | **PASS** |
| AT09 | Reservation Release | Đúng trình tự | Batch `[1,2]` -> `grant([])` -> Batch `[3,4]` -> `grant([])` | **PASS** |
| AT10 | Lease Expiration | Ngừng khi mất quyền | Đã kiểm chứng trong F1 & F8 (`pose_delta = 0.000000 m`) | **PASS** |

![5 Consecutive Crossing Runs](plots/crossing_runs_summary.svg)
![Separation Over Time](plots/separation_over_time.svg)

---

## 5. Kiểm thử Tiêm lỗi — Fault Injection (TASK F — 8/8 PASS)
Kết quả từ [fault_injection_results.json](logs/fault_injection_results.json) (chạy trên `Plant` thật & ROS 2 `ROS_DOMAIN_ID=73`):

| Mã | Kịch bản | Kết quả | Bằng chứng đo được |
|---|---|---|---|
| **F1** | Mất heartbeat Reservation | **PASS** | `moved=True`, sau lease 1.15s: `stopped_after_lease=True`, `suppressed_delta=1` |
| **F2** | Nhận Epoch cũ | **PASS** | `grant_epoch=5`, `granted=[0, 1]` giữ nguyên, `grant_errors_delta=0` |
| **F3** | Nhận Reservation Grant không hợp lệ (`[0, 2]`) | **PASS** | `grant_errors_delta=1`, `granted=[]` |
| **F4** | Robot chưa được cấp quyền nhận `cmd_vel` | **PASS** | `suppressed_delta=1`, `pose_delta=0.000000 m` |
| **F5** | Một robot không hoàn thành nhiệm vụ | **PASS** | `Fleet.blocked=True`, `next_dispatch=None` (khóa an toàn) |
| **F6** | Một Action Server không phản hồi | **PASS** | `wait_for_server_ready=False`, không cấp quyền |
| **F7** | Mất dữ liệu odometry / cmd watchdog | **PASS** | `watchdog_pose_delta=0.000000 m`, `stale_detected=True` |
| **F8** | Coordinator bị dừng (`kill`) khi robot đang chạy | **PASS** | Di chuyển `0.120 m` trước kill; sau lease expiry: `delta_after_kill=0.000000 m`, `suppressed_delta=1` |

---

## 6. Benchmark Hiệu năng & Tài nguyên (TASK G)
*(Số liệu đo thực tế bằng [collect_ros_metrics.py](collect_ros_metrics.py) trên Baseline và Crossing Run 1; phân biệt rõ Simulation/Episode time và Wall-clock time.)*

| Nhóm | Thông số | Baseline | Crossing |
|---|---|---|---|
| **ROS 2** | Odometry Frequency (`amr_1..4`) | `8.20 Hz` | `8.31 Hz` |
| **ROS 2** | LiDAR Frequency (`amr_1..4`) | `4.48 Hz` | `4.40 – 4.42 Hz` |
| **ROS 2** | `cmd_vel` Frequency (`amr_1..4`) | `10.93 – 19.30 Hz` | `19.98 – 24.80 Hz` |
| **ROS 2** | TF Age (mean / max) | `0.073 s` / `2.875 s` | `0.180 s` / `5.388 s` |
| **ROS 2** | Startup Time (17 lifecycle nodes) | `27.49 s` | `21.31 – 27.77 s` |
| **Tài nguyên** | Peak RAM (RSS tổng các tiến trình ROS 2) | `2074.22 MB` | `1903.57 MB` |
| **Tài nguyên** | Avg RAM | `1748.54 MB` | `1624.08 MB` |
| **Tài nguyên** | Peak CPU% / Avg CPU% (trên 4 logical CPUs) | `394.0%` / `320.82%` | `484.2%` / `325.65%` |
| **Tài nguyên** | Max ROS 2 Processes | `44` | `41` |
| **Thời gian** | Episode / Crossing Makespan vs Wall-clock | Wall-clock `84.38 s` | Crossing `39.39 – 40.42 s` / Wall-clock `75.53 – 77.24 s` |

---

## 7. Trực quan hóa 2D (TASK H) & Hạn chế còn tồn tại
- **Trực quan hóa HTML5 Canvas:** [visualization/index.html](visualization/index.html) (phát lại `crossing_trace.json` và `planned_paths.json`, có Play/Pause/Reset/Speed, hành lang `±0.40 m`, timeline grant/release, biểu đồ khoảng cách an toàn).
- **Hạn chế hiện tại:**
  1. Spatial Corridor Reservation hiện tại là bộ điều phối tập trung theo batch hành lang cố định, chưa phải Space-Time MAPF phân tán hoàn chỉnh trên ROS 2.
  2. Mô phỏng dùng `Plant` động học Differential Drive lý tưởng (`ground_truth_localization=true`), chưa kiểm thử động lực học, trượt bánh, hay AMCL/SLAM trên 4 robot đồng thời.
  3. Trên CPU 2 nhân, 4 stack Nav2 chạy song song có độ trễ lập lịch CPU (TF age max ~5.39 s lúc tải cao); không nên chạy thêm tiến trình `ros2cli` nặng đồng thời trong khi đang điều hướng.
