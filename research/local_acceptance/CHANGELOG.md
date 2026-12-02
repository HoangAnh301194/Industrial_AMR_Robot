# Changelog — Các thay đổi trong quá trình nghiệm thu Local

Base commit: `443c20f` (nhánh `simulation`)

## 1. Mã nguồn chính được chỉnh sửa
- [integration.py](file:///media/hoang_anh/5A1479B014798FAD/Industrial_AMR_Robot/research/ros2_headless/integration.py):
  - Bổ sung per-request timeout (`2.0s`), `remove_pending_request`, `poll_interval_sec=0.5`, `max_retries_per_node=60` trong `Probe.ready()`.
  - Bổ sung kiểm tra `/map_server/get_state` (`ACTIVE`) vào `Probe.ready()` (tổng 17 lifecycle nodes).
  - Bổ sung non-blocking callback drain (`spin_once(timeout_sec=0.0)`) trong `Probe.ready()` và `Probe.until()`.
- [run_ci.sh](file:///media/hoang_anh/5A1479B014798FAD/Industrial_AMR_Robot/research/ros2_headless/run_ci.sh):
  - Bổ sung `sleep 1` + `kill -KILL -- "-$pid"` trong `cleanup()` để dọn sạch tiến trình Nav2 giữa các lượt chạy.
  - Thêm `sleep 2` sau khi khởi chạy `nav2_1` (chứa `map_server`) để tránh nghẽn DDS discovery khi 4 stack khởi động cùng lúc.
- [nav2_params.yaml](file:///media/hoang_anh/5A1479B014798FAD/Industrial_AMR_Robot/src/factory_delivery_amr_navigation/config/nav2_params.yaml):
  - `bt_navigator.default_server_timeout`: `30` -> `500` (ms).
  - `controller_server.controller_frequency`: `15.0` -> `10.0` (Hz).
  - `controller_server.failure_tolerance`: `0.3` -> `1.0` (s).
  - `FollowPath.transform_tolerance`: `0.3` -> `1.0` (s).
  - `FollowPath.PathAlign.scale`: `32.0` -> `40.0`; `PathDist.scale`: `32.0` -> `48.0`.

## 2. Bộ công cụ & Báo cáo nghiệm thu mới (`research/local_acceptance/`)
- Thêm `collect_ros_metrics.py`, `run_acceptance_suite.sh`, `run_fault_injection.py`, `generate_artifacts.py`.
- Thêm `visualization/index.html` (giao diện HTML5 Canvas 2D phát lại dữ liệu thực).
- Xuất `benchmark.csv`, `acceptance_results.json`, `plots/*.svg`, `logs/*`, và các báo cáo Markdown.
