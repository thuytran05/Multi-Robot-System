# Kiến trúc Hệ thống — warehouse_amr_system

## 1. Tổng quan Kiến trúc

Hệ thống áp dụng mô hình công nghiệp **Centralized Fleet Management + Distributed Autonomous Navigation**:

- **Tầng Quản lý Đội xe Tập trung (Central Server):**
  - **Open-RMF Core (ROS 2 Jazzy):** `rmf_traffic_schedule`, `rmf_traffic_blockade`, `rmf_task_dispatcher` và `rmf_fleet_msgs/FleetState`.
  - **Fleet Adapter & Traffic Coordinator (`amr_fleet_adapter`):** Kết nối giữa trạng thái robot thời gian thực, đồ thị điều hướng (`warehouse_nav_graph.yaml`), khóa mutex hành lang hẹp, kiểm soát giao lộ, phát hiện/phá deadlock, điều phối trạm sạc độc quyền và giám sát an toàn (`Stop Robot`, `Stop Fleet`, giữ vùng chiếm dụng khi robot lỗi/mất kết nối).
  - **WMS Task Manager (`amr_task_manager`):** Giả lập nguồn đơn hàng kho phân loại (thủ công hoặc tự động có seed tái lập), hàng đợi ưu tiên, chấm điểm phân bổ theo ETA/khoảng cách/pin/tắc nghẽn và khóa an toàn pin trước khi nhận đơn.
  - **Backend API & WebSocket (`backend/`):** FastAPI + Uvicorn + ROS 2 DDS bridge + giao diện lưu trữ trừu tượng (`StorageBackend` — mặc định in-memory + file JSONL, sẵn sàng tích hợp SQLite/PostgreSQL).
  - **Commercial Web Dashboard (`frontend/`):** React + TypeScript + Tailwind + HTML5 Canvas Live Map (9 trang quản trị đầy đủ).
- **Tầng Tự hành Phân tán trên từng Robot (`/robot_01` .. `/robot_NN`):**
  - **`amr_description`:** Mô hình URDF/Xacro Differential Drive tham số hóa từ YAML (`wheel_diameter = 0.087 m`), gắn tiền tố frame `robot_XX/`.
  - **`amr_localization`:** `robot_localization` EKF (hợp nhất `odom/unfiltered` + `imu/data`, **duy nhất** sở hữu `robot_XX/odom -> robot_XX/base_footprint`) + Nav2 AMCL (định vị trên bản đồ chung `/map`, **duy nhất** sở hữu `map -> robot_XX/odom`). Không sử dụng ground-truth pose làm đầu vào định vị.
  - **`amr_navigation`:** Stack Nav2 độc lập cho từng robot (Planner, Regulated Pure Pursuit Controller, Smoother, Behavior Server, Velocity Smoother, Local/Global Costmaps).
  - **`amr_robot_agent`:** Safety Velocity Guard 20 Hz (timeout lệnh `0.5 s`, khóa `SOFTWARE_STOP`, watchdog heartbeat từ server, dừng khẩn cục bộ theo LiDAR phía trước), mô phỏng pin SOC, xử lý pickup/drop-off và phát telemetry chuẩn hóa.

## 2. Nguồn Chân lý Duy nhất cho Tọa độ Kho (Single Source of Truth)

Toàn bộ không gian kho `20.0 m × 15.0 m` (gốc tọa độ `(0, 0)` tại góc Tây-Nam) được định nghĩa duy nhất trong `config/warehouse/warehouse_layout.yaml`. Script `scripts/generate_warehouse_assets.py` tự động sinh và kiểm tra nhất quán:
1. Thế giới Gazebo Harmonic: `ros2_ws/src/amr_simulation/worlds/warehouse_sorting.sdf`
2. Bản đồ Occupancy Grid cho Nav2/AMCL: `ros2_ws/src/amr_simulation/maps/warehouse_sorting.pgm` + `.yaml`
3. Đồ thị điều hướng Open-RMF: `config/rmf/warehouse_nav_graph.yaml`
4. Danh bạ trạm chức năng: `config/warehouse/stations.yaml`
5. Dữ liệu Live Map của Dashboard: đọc trực tiếp qua `GET /api/layout`.

## 3. Cô lập Multi-Robot & Cô lập Host

- **Namespace Isolation:** Mọi topic/action/service của từng robot nằm gọn dưới `/robot_XX/*`; cấu hình số robot hoàn toàn từ YAML (`dev_1`, `standard_5`, `scale_10`, `stress_20`), không hard-code 5 robot trong mã nguồn.
- **TF Isolation:** Dùng chung khung toàn cục `map` với tiền tố frame `robot_XX/*`. Gazebo DiffDrive TF được chuyển hướng khỏi `/tf` để đảm bảo mỗi cạnh TF có đúng **1 publisher duy nhất**.
- **Host Docker Isolation:** Compose project `warehouse_amr_system`, mạng bridge riêng `warehouse_amr_net`, volume riêng, `ROS_DOMAIN_ID=77` (cấu hình được), cổng bind nội bộ `127.0.0.1:18080` và `127.0.0.1:15173`.
