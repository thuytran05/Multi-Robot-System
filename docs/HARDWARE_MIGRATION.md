# Hướng dẫn Chuyển đổi Sim2Real (Hardware Migration Guide)

> **Trạng thái Phase 8 & Phase 9:** `DEFERRED` (Chưa triển khai phần cứng thật). Tài liệu này mô tả chính xác hợp đồng giao tiếp (interface contract), các thông số đang giả định (`SIMULATION_ASSUMPTION`) cần đo đạc thực tế, quy trình hiệu chỉnh và danh sách kiểm tra an toàn trước khi triển khai 3 robot thật.

## 1. Kiến trúc Sim2Real dùng chung Interface

Toàn bộ tầng Fleet Management (Open-RMF, `amr_fleet_adapter`, `amr_task_manager`), Localization (EKF + AMCL), Navigation (Nav2), Backend FastAPI và Web Dashboard giữ nguyên **không thay đổi logic** khi chuyển từ mô phỏng (`mode:=sim`) sang robot thật (`mode:=real`), miễn là mỗi robot thật (`robot_01`, `robot_02`, `robot_03`) giữ đúng hợp đồng ROS 2 topic và TF dưới đây:

| Topic / Interface | Message Type | Hướng | Simulation | Real Hardware (Phase 8) |
| --- | --- | --- | --- | --- |
| `/<ns>/cmd_vel` | `geometry_msgs/msg/Twist` | Input | Gazebo `DiffDrive` | ESP32-S3 qua `micro_ros_agent` |
| `/<ns>/odom/unfiltered` | `nav_msgs/msg/Odometry` | Output | Gazebo `DiffDrive` | ESP32-S3 wheel encoders |
| `/<ns>/odom` | `nav_msgs/msg/Odometry` | Output | `robot_localization` EKF | `robot_localization` EKF (giống hệt) |
| `/<ns>/scan` | `sensor_msgs/msg/LaserScan` | Output | Gazebo `gpu_lidar` | `ydlidar_ros2_driver` |
| `/<ns>/imu/data` | `sensor_msgs/msg/Imu` | Output | Gazebo `imu` | ESP32-S3 MPU6050 |
| `/<ns>/joint_states` | `sensor_msgs/msg/JointState` | Output | Gazebo `JointStatePublisher` | ESP32-S3 encoder ticks |
| `/<ns>/battery_state` | `sensor_msgs/msg/BatteryState` | Output | `amr_robot_agent` battery model | ESP32-S3 ADC voltage divider |
| `/tf` (`<ns>/odom -> <ns>/base_footprint`) | `tf2_msgs/msg/TFMessage` | Output | Duy nhất EKF | Duy nhất EKF |

## 2. Danh sách Thông số Cần Đo Thực tế trước khi Chạy Robot Thật

Mọi thông số gắn nhãn `SIMULATION_ASSUMPTION` trong `ros2_ws/src/amr_description/config/diff_drive_profile.yaml` phải được đo trên robot thật trước khi chạy:

1. **Thông số đã xác nhận (`CONFIRMED_SPEC`):**
   - Kiểu truyền động: Differential Drive (2 bánh chủ động + bánh đỡ thụ động).
   - Đường kính bánh xe: `0.087 m` (`wheel_radius = 0.0435 m`).
   - LiDAR: YDLIDAR (cần xác nhận model chính xác trên nhãn thiết bị).
   - IMU: MPU6050.
   - Máy tính trên robot: Raspberry Pi (ROS 2 Jazzy) + MCU ESP32-S3 qua micro-ROS.
2. **Thông số bắt buộc phải đo & cập nhật (`SIMULATION_ASSUMPTION` -> đo thực tế):**
   - `wheel_separation`: đo khoảng cách tâm-đến-tâm 2 bánh chủ động (chính xác tới `1 mm`).
   - `base_length`, `base_width`, `base_height`, `ground_clearance` và `footprint` trong Nav2.
   - `base_mass` và vị trí trọng tâm (ảnh hưởng tới gia tốc/phanh an toàn).
   - **Encoder CPR:** nâng bánh khỏi sàn, xoay đúng 10 vòng bánh xe và chia tổng xung cho 10.
   - **Tốc độ tối đa, gia tốc tối đa và quãng đường phanh** trên nền kho thực tế (có tải và không tải).
   - **Model YDLIDAR chính xác:** cập nhật `baudrate`, `range_min`, `range_max`, `frequency` trong `config/hardware_templates/ydlidar_template.yaml`.
   - **Cảm biến điện áp pin (ADC):** hiệu chỉnh hệ số cầu phân áp đo bằng đồng hồ vạn năng trước khi kích hoạt tự động sạc.
   - **Tải trọng tối đa & tương thích mạch cầu H / motor driver.**

## 3. Các File Template Phần cứng Đã Chuẩn bị

Thư mục `config/hardware_templates/` và `ros2_ws/src/amr_hardware/` chứa đầy đủ template:
- `config/hardware_templates/raspberry_pi_bringup.yaml`: cấu hình Raspberry Pi, udev symlink (`/dev/amr_esp32`, `/dev/amr_lidar`), ROS 2 Jazzy, CycloneDDS.
- `config/hardware_templates/esp32s3_microros.yaml`: cấu hình micro-ROS serial `921600 baud`, danh sách topic, watchdog `500 ms` và bắt buộc bật `WDT_TIMEOUT` (khắc phục điểm yếu từ firmware cũ).
- `config/hardware_templates/ydlidar_template.yaml`: cấu hình driver YDLIDAR ROS 2 Jazzy.
- `config/hardware_templates/mpu6050_template.yaml`: quy trình hiệu chỉnh bias gyro Z và trục tọa độ MPU6050.
- `config/hardware_templates/diff_drive_calibration.yaml`: quy trình kiểm tra chiều quay, hiệu chỉnh `wheel_radius` (chạy thẳng `2.00 m`) và `wheel_separation` (xoay tại chỗ `360°`).
- `config/hardware_templates/network_dds_template.yaml`: quy hoạch IP tĩnh cho 3 robot (`robot_01..03`), VLAN riêng, khuyến nghị SROS2 DDS Security (không dựa duy nhất vào `ROS_DOMAIN_ID`).
- `ros2_ws/src/amr_hardware/launch/real_robot_template.launch.py`: launch template dùng `use_sim_time:=false`.

## 4. Quy trình Kiểm thử An toàn Bắt buộc (Pre-Flight Safety Gate)

> **CẢNH BÁO AN TOÀN:** Chức năng `Stop Robot` và `Stop Fleet` trong phần mềm **KHÔNG** thay thế nút dừng khẩn cấp vật lý (Hardware E-Stop). Trước khi cho robot thật chạy trên sàn, bắt buộc phải có công tắc E-Stop vật lý ngắt nguồn trực tiếp mạch động lực motor.

1. **Test không tải (nâng bánh khỏi mặt sàn):**
   - Kiểm tra nút E-Stop vật lý ngắt motor ngay lập tức.
   - Gửi `cmd_vel` tiến (`+0.1 m/s`) -> xác nhận cả 2 bánh quay tiến; gửi xoay (`+0.3 rad/s`) -> bánh phải tiến, bánh trái lùi.
   - Ngừng gửi `cmd_vel` -> xác nhận firmware dừng bánh trong `<= 500 ms`.
2. **Test cảm biến & TF:**
   - Chạy `scripts/validate_tf.py --robots robot_01` với `use_sim_time:=false`.
   - Xác nhận `/robot_01/scan` không bị ngược chiều và khớp khung `robot_01/laser_link`.
   - Xác nhận chỉ duy nhất EKF publish `robot_01/odom -> robot_01/base_footprint`.
3. **Test đơn lẻ 1 robot (`robot_01`) ở tốc độ thấp (`0.25 m/s`):**
   - Tạo bản đồ kho thật bằng SLAM Toolbox, kiểm chứng AMCL + Nav2.
   - Test tránh vật cản tĩnh/động và test ngắt Wi-Fi (xác nhận robot vào `SAFE_STOP` sau timeout).
4. **Mở rộng lên đội hình 3 robot thật (Phase 9):**
   - Gán `robot_01`, `robot_02`, `robot_03` vào `config/fleet/real_3.yaml` (tạo từ mẫu `standard_5.yaml`).
   - Kết nối về Central Server chạy Open-RMF + Backend + Dashboard qua mạng Wi-Fi công nghiệp tách biệt (VLAN + WPA3 + SROS2).
