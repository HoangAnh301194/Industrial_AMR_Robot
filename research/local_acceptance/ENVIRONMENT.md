# Môi trường Thực nghiệm Local (Ubuntu 22.04 / ROS 2 Humble)

- **Ngày kiểm thử:** 2026-12-02
- **Hệ điều hành:** Ubuntu 22.04.5 LTS (`jammy`)
- **ROS Distribution:** ROS 2 Humble (`ros_distro=humble`)
- **RMW Implementation:** `rmw_fastrtps_cpp`
- **ROS_DOMAIN_ID:** mặc định shell `94` (`run_ci.sh` cô lập thành `71` cho `baseline`, `72` cho `crossing`, `73` cho `fault_injection`)
- **ROS_LOCALHOST_ONLY:** mặc định `0` (`run_ci.sh` đặt `1`)
- **Python:** Python `3.10.12`
- **CPU:** 11th Gen Intel(R) Core(TM) i3-1115G4 @ 3.00GHz (2 cores / 4 threads)
- **RAM:** 11 GiB total (~8.1 GiB available, Swap: 0B)
- **Nav2 Packages:** Đầy đủ `nav2_map_server`, `nav2_planner`, `nav2_controller`, `nav2_behaviors`, `nav2_bt_navigator`, `nav2_velocity_smoother`, `nav2_smoother`, `nav2_waypoint_follower`, `nav2_lifecycle_manager`, `nav2_amcl`, `nav2_costmap_2d`, `nav2_navfn_planner`, `nav2_dwb_controller`.
- **Commit gốc được kiểm thử:** `443c20f` (nhánh `simulation`) + các bản vá local trong [integration.py](file:///media/hoang_anh/5A1479B014798FAD/Industrial_AMR_Robot/research/ros2_headless/integration.py), [run_ci.sh](file:///media/hoang_anh/5A1479B014798FAD/Industrial_AMR_Robot/research/ros2_headless/run_ci.sh), và [nav2_params.yaml](file:///media/hoang_anh/5A1479B014798FAD/Industrial_AMR_Robot/src/factory_delivery_amr_navigation/config/nav2_params.yaml).
