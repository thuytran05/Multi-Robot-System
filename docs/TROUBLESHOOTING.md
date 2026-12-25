# Hướng dẫn Xử lý Sự cố (Troubleshooting Guide)

## 1. Xung đột cổng `18080` hoặc `15173`
- **Triệu chứng:** `docker compose up` báo `address already in use`.
- **Khắc phục:** Mở file `.env`, đổi `BACKEND_PORT` và/hoặc `FRONTEND_PORT` sang cổng trống (ví dụ `18090`, `15183`), rồi chạy:
  ```bash
  make restart
  ```

## 2. Xung đột `ROS_DOMAIN_ID` với dự án ROS khác trên host
- **Triệu chứng:** Thấy topic lạ không thuộc `warehouse_amr_system` trong `ros2 topic list`.
- **Khắc phục:** Hệ thống mặc định chạy trên mạng Docker bridge riêng `warehouse_amr_net` và `ROS_DOMAIN_ID=77`. Nếu cần đổi, chỉnh `ROS_DOMAIN_ID` trong `.env` (tránh `0` và `44`) rồi chạy `make restart`.

## 3. Dashboard hiển thị `Simulation Offline` hoặc không thấy robot
- **Nguyên nhân:** Container backend & frontend đã bật, nhưng tiến trình ROS 2 simulation chưa khởi chạy hoặc đang khởi động.
- **Khắc phục:**
  ```bash
  make demo-5
  # Kiểm tra log mô phỏng:
  docker compose -f docker/compose.yaml exec amr_ros tail -n 50 /workspace/benchmarks/logs/sim_launch.log
  ```

## 4. Lỗi thiếu `amr_interfaces` khi chạy backend hoặc script
- **Nguyên nhân:** ROS 2 workspace chưa được build trong volume `warehouse_amr_ros_install`.
- **Khắc phục:**
  ```bash
  make build-ros
  docker compose -f docker/compose.yaml restart amr_backend
  ```

## 5. Gazebo RTF thấp hoặc CPU cao khi chạy 10–20 robot
- **Nguyên nhân:** Chạy đồng thời 10–20 robot vật lý Gazebo + LiDAR + Nav2 vượt quá tài nguyên CPU/RAM của laptop.
- **Khắc phục:**
  - Luôn giữ `SIM_HEADLESS=true` khi chạy >= 5 robot.
  - Để stress test tầng đội xe/traffic/Open-RMF ở quy mô 10–20 robot, sử dụng profile `lightweight` (được phân tách rõ khỏi Gazebo physics):
    ```bash
    make scale-20 SIM_ENGINE=lightweight
    ```

## 6. Lỗi TF không đầy đủ khi chạy `make validate-tf`
- **Nguyên nhân:** Một số node AMCL/EKF/Gazebo cần 8–15 giây sau khi spawn để kích hoạt lifecycle.
- **Khắc phục:** Đợi ~15 giây sau `make demo-5` rồi chạy lại:
  ```bash
  make validate-tf FLEET_PROFILE=standard_5
  ```

## 7. Mở giao diện Gazebo GUI (`SIM_HEADLESS=false`) bị lỗi X11
- **Khắc phục:**
  ```bash
  xhost +local:docker
  make up-gui
  make demo-1 SIM_HEADLESS=false
  ```

## 8. Quyền truy cập Docker (`permission denied while trying to connect to Docker daemon`)
- **Khắc phục:** Thêm user vào nhóm `docker` và đăng nhập lại:
  ```bash
  sudo usermod -aG docker $USER
  newgrp docker
  ```
