# Tài liệu Bàn giao Kỹ thuật — `warehouse_amr_system`

## 1. Tóm tắt Trạng thái Dự án

- **Repository đích:** `https://github.com/thuytran05/Multi-Robot-System` (branch `main`)
- **Legacy Reference (chỉ đọc, không chỉnh sửa):** `https://github.com/thuytran05/ws` (commit `69dc9bda633d2ca2221cce5bbb41f7ab131692cf`)
- **Mức độ hoàn thiện MVP:** Hoàn tất kiểm chứng từ **Phase 0 đến Phase 7**; **Phase 8 (Sim2Real Integration)** và **Phase 9 (3 Real Robot Fleet)** được giữ ở trạng thái `DEFERRED` theo đúng yêu cầu, đã chuẩn bị đầy đủ interface, template cấu hình và tài liệu chuyển đổi.

## 2. Trạng thái Từng Phase

| Phase | Nội dung | Trạng thái | Bằng chứng chính |
| --- | --- | --- | --- |
| Phase 0 | Project Foundation, Legacy Audit, Agent Config, Isolated Docker | `PASS` | `colcon build` 10 pkgs, `ROS_DOMAIN_ID=77`, `airport_guide_*` nguyên vẹn |
| Phase 1 | Single Robot Differential Drive Simulation (`dev_1`) | `PASS` | `validate_tf.py` PASS, Scenario 1 Nav2 `0.14m` trong `9.4s`, sorting `68.3s` |
| Phase 2 | Multi-Robot Simulation (`standard_5`, `scale_10`, `stress_20`) | `PASS` | 5 & 10 robot Gazebo PASS TF; 10 & 20 robot Lightweight PASS TF |
| Phase 3 | Open-RMF Fleet Management | `PASS` | `rmf_traffic_schedule`, `rmf_traffic_blockade`, `rmf_task_dispatcher`, `/fleet_states` & `rmf_adapter` Jazzy `2.7.3` |
| Phase 4 | Task and Traffic Coordination | `PASS` | One-way highways + narrow-aisle mutex + station cap=1 -> `0` collisions, `0` deadlocks |
| Phase 5 | Warehouse Operations (`20m × 15m`, Charging, Safety) | `PASS` | Single-source layout generator, auto-charging `20% -> 96.5% -> IDLE`, `Stop Fleet` PASS |
| Phase 6 | Backend FastAPI + Commercial 9-Page Dashboard | `PASS` | `9/9` pytest (REST + WS), Vite/TS build PASS, live `15173 -> 18080 -> ROS 2` verified |
| Phase 7 | Testing, Benchmarks, Docs & Release | `PASS` | 5 benchmark JSON thực tế, 30-section `INSTALLATION.md`, full handover docs |
| Phase 8 | Sim2Real Integration | `DEFERRED` | 6 template phần cứng + `amr_hardware` + `docs/HARDWARE_MIGRATION.md` |
| Phase 9 | Real Robot Fleet (3 robots) | `DEFERRED` | Roadmap & kiến trúc Wi-Fi/CycloneDDS/SROS2 sẵn sàng |

## 3. Thành phần Tái sử dụng / Chuyển thể từ Legacy vs Tự phát triển

- **Tái sử dụng / Chuyển thể từ `thuytran05/ws` (Apache-2.0):**
  - Mẫu cấu trúc URDF/Xacro `gz-sim-diff-drive-system` + `gz-sim-joint-state-publisher-system` (được viết lại sạch cho multi-robot prefix `robot_XX/`, `wheel_radius=0.0435m`, tắt Gazebo TF).
  - Mẫu cấu hình EKF 2D (`robot_localization`) kết hợp `odom/unfiltered` + `imu/data` (sửa non-holonomic `vy=false` và tham số hóa namespace `/**`).
  - Mẫu watchdog timeout lệnh vận tốc `0.5s` (nâng cấp thành Safety Velocity Guard 20 Hz kèm LiDAR stop & fleet heartbeat).
  - Kế hoạch tái sử dụng `micro-ROS-Agent` (Apache-2.0) cho Phase 8.
  - **Loại trừ hoàn toàn:** `airport_robot_voice`, `person_tracking`, `ros2_astra_camera`, `sllidar_ros2`, thông số Mecanum cũ, và DevContainer `--privileged`/`--net=host`.
- **Phát triển mới hoàn toàn:**
  - Single-source-of-truth warehouse layout generator (`scripts/generate_warehouse_assets.py`) sinh đồng bộ SDF + PGM/YAML + Open-RMF nav graph + stations.
  - Toàn bộ 10 ROS 2 Jazzy package (`amr_interfaces`, `amr_description`, `amr_simulation`, `amr_localization`, `amr_navigation`, `amr_robot_agent`, `amr_fleet_adapter`, `amr_task_manager`, `amr_bringup`, `amr_hardware`).
  - CycloneDDS multi-robot config (`config/rmf/cyclonedds.xml` với `ParticipantIndex=none`).
  - Backend FastAPI + WebSocket + `StorageBackend` interface (`backend/`).
  - Commercial Web Dashboard 9 trang (`frontend/`).
  - Bộ công cụ kiểm chứng TF (`scripts/validate_tf.py`), benchmark tái lập (`scripts/run_benchmark.py`), scenario verifier (`scripts/verify_scenarios.py`), và bộ Antigravity Rules/Skills/Workflows/Context (`.agents/`).

## 4. Các Vấn đề Tồn đọng & Giới hạn đã Ghi nhận

1. **Giới hạn CPU Gazebo Harmonic ở quy mô > 10 robot:** ThinkPad P15 Gen 2 đạt `93.2%` CPU ở 10 robot Gazebo (`RTF=0.938`), không đủ chạy 20 robot Gazebo đồng thời (dùng `SIM_ENGINE=lightweight` cho stress test 20 robot).
2. **Mật độ hành lang ở `stress_20` trong kho `20 m × 15 m`:** 20 robot trong không gian 27 nút hành lang gây tắc nghẽn hàng đợi cao dù `0` va chạm và `0` deadlock; cần layout kho lớn hơn (`40 m × 30 m`) khi vận hành 20 robot thực tế.
3. **Thông số phần cứng giả định (`SIMULATION_ASSUMPTION`):** Toàn bộ kích thước khung, khối lượng, quán tính, `wheel_separation`, `encoder_cpr`, model YDLIDAR cụ thể và dung lượng pin cần đo đạc thực tế trước Phase 8 (liệt kê chi tiết tại `docs/HARDWARE_MIGRATION.md`).
4. **Phạm vi kiểm chứng cài đặt:** Đã kiểm chứng đầy đủ trên ThinkPad P15 Gen 2 trong môi trường Docker cô lập mới; chưa kiểm chứng trên một máy vật lý thứ hai độc lập.

## 5. Lộ trình Chuyển sang 3 Robot Thật (Phase 8 -> Phase 9)

1. Đo đạc các thông số vật lý thực tế và cập nhật `ros2_ws/src/amr_description/config/diff_drive_profile.yaml`.
2. Lắp đặt nút **Hardware E-Stop vật lý** ngắt nguồn trực tiếp mạch động lực motor.
3. Nạp firmware micro-ROS ESP32-S3 (bật `WDT_TIMEOUT`, watchdog `500 ms`) theo `config/hardware_templates/esp32s3_microros.yaml` và hiệu chỉnh encoder/odometry theo `diff_drive_calibration.yaml`.
4. Kiểm thử đơn lẻ `robot_01` bằng `ros2 launch amr_hardware real_robot_template.launch.py` ở tốc độ thấp (`0.25 m/s`), kiểm tra `scripts/validate_tf.py`.
5. Tạo `config/fleet/real_3.yaml`, triển khai mạng Wi-Fi VLAN + SROS2 theo `network_dds_template.yaml` và kết nối 3 robot về Central Server Open-RMF + Dashboard hiện có.
