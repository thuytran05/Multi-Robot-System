# Hướng dẫn Cài đặt và Vận hành — `warehouse_amr_system`

Tài liệu này là hướng dẫn cài đặt hoàn chỉnh theo dạng **copy-paste từng lệnh** dành cho người dùng mới chưa từng chạy dự án. Toàn bộ hệ thống chạy cô lập hoàn toàn trong Docker (`COMPOSE_PROJECT_NAME=warehouse_amr_system`), không ghi đè cấu hình ROS trên máy host và không ảnh hưởng tới các dự án Docker khác đang chạy cùng máy.

---

## 1. Yêu cầu hệ điều hành

- **Khuyến nghị:** Ubuntu 22.04 LTS hoặc Ubuntu 24.04 LTS (64-bit, x86_64).
- **Bên trong container:** Tự động dùng chuẩn **Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic + Nav2 + Open-RMF** (không cần cài ROS 2 hay Gazebo lên máy host).

## 2. Yêu cầu CPU, RAM, GPU và Disk

| Thành phần | Tối thiểu (1–5 robot headless) | Khuyến nghị (5–10 robot Gazebo / Dashboard) |
| --- | --- | --- |
| **CPU** | 4 cores / 8 threads | 8 cores / 16 threads (ví dụ Intel i7-11850H) |
| **RAM** | 16 GB | 32 GB (5 robot Gazebo dùng ~7.5 GB) |
| **GPU** | Không bắt buộc ở headless mode | NVIDIA GPU >= 4 GB VRAM + NVIDIA Container Toolkit (nếu mở Gazebo GUI) |
| **Ổ cứng trống** | >= 20 GB | >= 30 GB SSD |

Kiểm tra nhanh tài nguyên máy ở chế độ read-only:
```bash
lscpu | grep -E 'Model name|CPU\(s\):' && free -h && df -h /
```

## 3. Cài đặt Git

```bash
sudo apt-get update
sudo apt-get install -y git make curl
git --version
```

## 4. Cài đặt Docker Engine

Nếu máy chưa có Docker Engine (Ubuntu):
```bash
sudo apt-get update
sudo apt-get install -y ca-certificates curl gnupg
sudo install -m 0755 -d /etc/apt/keyrings
curl -fsSL https://download.docker.com/linux/ubuntu/gpg | sudo gpg --dearmor -o /etc/apt/keyrings/docker.gpg
sudo chmod a+r /etc/apt/keyrings/docker.gpg

echo \
  "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.gpg] https://download.docker.com/linux/ubuntu \
  $(. /etc/os-release && echo "$VERSION_CODENAME") stable" | \
  sudo tee /etc/apt/sources.list.d/docker.list > /dev/null

sudo apt-get update
sudo apt-get install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
docker --version
```

## 5. Cài đặt Docker Compose

Plugin `docker compose` (v2) đã được cài ở bước 4. Xác nhận phiên bản (`>= 2.20`):
```bash
docker compose version
```

## 6. Cấu hình quyền Docker an toàn

Cho phép tài khoản hiện tại chạy Docker mà không cần `sudo` (không thay đổi Docker daemon config của hệ thống):
```bash
sudo usermod -aG docker "$USER"
newgrp docker
docker ps
```

## 7. Clone repository

```bash
git clone https://github.com/thuytran05/Multi-Robot-System.git
cd Multi-Robot-System
```

## 8. Checkout release hoặc commit phù hợp

Kiểm tra nhánh chính và commit mới nhất (hoặc tag release nếu có):
```bash
git fetch --all --tags
git checkout main
git log -n 5 --oneline
```

## 9. Khởi tạo environment configuration

Tạo file `.env` từ mẫu chuẩn (mặc định cô lập `AMR_ROS_DOMAIN_ID=77`, cổng Backend `18080`, Dashboard `15173`):
```bash
make init
```

Kiểm tra không có xung đột cổng và xem trạng thái host ở chế độ read-only:
```bash
make check-env
```

*(Nếu cổng `18080` hoặc `15173` đã bị ứng dụng khác sử dụng — hoặc khi chạy một bản clean checkout song song — hãy đổi `COMPOSE_PROJECT_NAME`, `AMR_RESOURCE_PREFIX`, `AMR_ROS_DOMAIN_ID`, `BACKEND_PORT`, `FRONTEND_PORT` trong `.env` để cô lập hoàn toàn container, network và volume.)*

## 10. Build Docker images

Lệnh một bước xây dựng cả image ROS 2 Jazzy + Gazebo Harmonic + Nav2 + Open-RMF và image Frontend Dashboard:
```bash
make build
```

*(Lần build đầu tiên tải khoảng ~2 GB gói ROS 2 Jazzy & Open-RMF, mất khoảng 5–10 phút tùy tốc độ mạng.)*

## 11. Build ROS workspace

Khởi động container nền và biên dịch toàn bộ 10 ROS 2 package trong volume riêng `warehouse_amr_ros_install`:
```bash
make up
make build-ros
docker compose --env-file .env -f docker/compose.yaml restart amr_backend
```

## 12. Start system

Khởi động toàn bộ stack Docker (`warehouse_amr_ros`, `warehouse_amr_backend`, `warehouse_amr_frontend`):
```bash
make up
```

Xác nhận backend và frontend đã sẵn sàng:
```bash
curl -s http://127.0.0.1:18080/api/health
```

## 13. Start Gazebo

Gazebo Harmonic được khởi chạy tự động cùng bản đồ kho `20 m × 15 m` và stack định vị/điều hướng khi chạy:
```bash
make start-sim FLEET_PROFILE=standard_5 SIM_ENGINE=gazebo SIM_HEADLESS=true
```

Nếu muốn bật giao diện đồ họa Gazebo GUI (khi máy có màn hình X11/NVIDIA):
```bash
xhost +local:docker
make up-gui
make start-sim FLEET_PROFILE=dev_1 SIM_ENGINE=gazebo SIM_HEADLESS=false
```

## 14. Start Open-RMF

Các node lõi Open-RMF (`rmf_traffic_schedule`, `rmf_traffic_blockade`, `mutex_group_supervisor`, `rmf_task_dispatcher`) và `amr_fleet_adapter` (`EasyFullControl`) được tự động khởi chạy đồng bộ cùng `warehouse_system.launch.py`. Kiểm tra các robot đã đăng ký vào Open-RMF Traffic Schedule và trạng thái `/fleet_states`:
```bash
docker compose --env-file .env -f docker/compose.yaml exec -T amr_ros bash -c \
  "source /opt/ros/jazzy/setup.bash && ros2 topic echo /rmf_traffic/participants --qos-durability transient_local --qos-reliability reliable --once"
```

## 15. Start dashboard

Dịch vụ `amr_backend` (FastAPI + WebSocket) và `amr_frontend` (React/TypeScript + Nginx reverse proxy) tự động chạy khi thực thi `make up`. Kiểm tra trạng thái 3 container thuộc riêng dự án:
```bash
docker compose --env-file .env -f docker/compose.yaml ps
```

## 16. Truy cập dashboard

Mở trình duyệt web trên máy host tại địa chỉ nội bộ:
- **Commercial AMR Control Center (Dashboard):** `http://127.0.0.1:15173`
- **Backend REST API Swagger Docs:** `http://127.0.0.1:18080/docs`
- **Live WebSocket Telemetry:** `ws://127.0.0.1:15173/ws`

## 17. Chạy demo 1 robot (Debug — kho mặc định `warehouse_large` `36 m × 24 m`)

- **NVIDIA GPU headless (tận dụng RTX GPU qua EGL cho `gpu_lidar`, tự động fallback CPU nếu không có GPU):**
  ```bash
  make demo-1-gpu
  ```
- **NVIDIA GPU + Gazebo 3D GUI (mở cửa sổ mô phỏng 3D trực quan):**
  ```bash
  make check-gpu
  make demo-1-gui
  ```
- **CPU-compatible headless (fallback cho máy không có GPU NVIDIA):**
  ```bash
  make demo-1
  ```

Xác nhận cây TF chuẩn (1 publisher duy nhất mỗi transform):
```bash
make validate-tf FLEET_PROFILE=dev_1
```

## 18. Chạy demo 5 robot (Chế độ vận hành tiêu chuẩn — kho mặc định `36 m × 24 m`)

- **NVIDIA GPU headless (khuyến nghị chạy dài hạn / benchmark — RTF ~1.0, giảm tải CPU):**
  ```bash
  make demo-5-gpu
  ```
- **NVIDIA GPU + Gazebo 3D GUI (quan sát trực tiếp 5 robot 3D trong kho `36 m × 24 m`):**
  ```bash
  make demo-5-gui
  ```
- **CPU-compatible headless (fallback cho máy không có GPU NVIDIA):**
  ```bash
  make demo-5
  ```

Đợi ~20–30 giây để 5 stack Nav2 + AMCL khởi tạo, sau đó xác nhận TF toàn đội:
```bash
make validate-tf FLEET_PROFILE=standard_5
```

## 19. Chuyển đổi chế độ & Rebuild Frontend khi sửa giao diện

- Mọi lệnh `make demo-1*`, `make demo-5*`, `make up*` đều tự động chạy `make stop-sim` trước khi khởi động chế độ mới, tránh tiến trình ROS 2/Gazebo cũ sót lại.
- Khi thay đổi mã nguồn giao diện trong `frontend/src/`, rebuild và khởi động lại duy nhất container Frontend bằng:
  ```bash
  make build-frontend
  ```

## 20. Lưu ý phạm vi quy mô đội xe (Cập nhật Phase 7.3)

Phạm vi vận hành chính thức trên ThinkPad P15 Gen 2 tập trung vào **5 robot Gazebo full-physics** trên bản đồ kho rộng **`warehouse_large` (`36 m × 24 m`)** cùng **1 robot debug (`dev_1`)**. Các target/profile 10–20 robot đã được loại bỏ khỏi cấu hình vận hành để tối ưu chất lượng mô phỏng 5 robot (dữ liệu benchmark lịch sử vẫn lưu nguyên tại `benchmarks/results/` để tham khảo; kiến trúc backend/adapter/launch vẫn cấu hình động qua YAML, không hardcode 5 robot).

## 21. Chạy headless mode & Giám sát GPU

Headless mode được bật **mặc định** (`SIM_HEADLESS=true`) để tối ưu CPU/RAM và không mở cửa sổ GUI/RViz thừa:
```bash
# Headless CPU fallback
make demo-5 SIM_HEADLESS=true

# Headless tận dụng NVIDIA GPU (EGL)
make demo-5-gpu

# Kiểm tra GPU utilization & VRAM thực tế từ máy host
make check-gpu
nvidia-smi
```
Chi tiết đầy đủ về kiến trúc GPU offloading và benchmark CPU vs GPU xem tại [docs/GPU_ACCELERATION.md](./GPU_ACCELERATION.md) và [docs/GAZEBO_GUI_TROUBLESHOOTING.md](./GAZEBO_GUI_TROUBLESHOOTING.md).

## 22. Tạo task thủ công

- **Cách 1 (Trên Web Dashboard):** Mở trang **Task Management** -> chọn `Pickup Station` (`INBOUND_1..3`), `Sorting Destination` (`SORTING_A..D`), `Priority` (`1..4`) -> nhấn **Dispatch Task**.
- **Cách 2 (Qua REST API / terminal):**
  ```bash
  curl -X POST http://127.0.0.1:15173/api/tasks \
    -H "Content-Type: application/json" \
    -d '{"pickup_station":"INBOUND_1","dropoff_station":"SORTING_A","priority":3,"parcel_id":"PKG-MANUAL-01"}'
  ```

## 23. Bật automatic task generation

- **Cách 1 (Trên Web Dashboard):** Nhấn nút **Auto WMS: OFF -> ON** trên thanh trên cùng hoặc tùy chỉnh chu kỳ (`interval_sec`) và `seed` tại trang **Task Management**.
- **Cách 2 (Qua REST API):**
  ```bash
  curl -X POST http://127.0.0.1:15173/api/tasks/auto \
    -H "Content-Type: application/json" \
    -d '{"enabled":true,"interval_sec":10.0,"seed":42}'
  ```

## 24. Chạy benchmark

Đảm bảo mô phỏng đang chạy (ví dụ `make demo-5`), sau đó chạy script benchmark tái lập với seed cố định:
```bash
make benchmark TASK_SEED=42
```

Hoặc chạy chuẩn hóa theo phương pháp công bằng Phase 7.1 (`seed=42`, `warmup=12s`, `10` đơn giãn cách `6s`, cửa sổ đo `180s`, có kiểm toán ground-truth):
```bash
docker compose --env-file .env -f docker/compose.yaml exec -T amr_ros bash -c \
  "source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && \
   python3 /workspace/scripts/run_benchmark.py --profile standard_5 --engine gazebo \
   --seed 42 --trial 1 --tasks 10 --arrival-interval-s 6.0 --warmup-s 12.0 --duration 180.0 \
   --output /workspace/benchmarks/custom_run.json"
```

## 25. Kiểm tra logs

- Xem logs tổng hợp của các Docker container:
  ```bash
  make logs
  ```
- Xem log chi tiết quá trình launch ROS 2 / Gazebo / Nav2 / Open-RMF:
  ```bash
  tail -f benchmarks/logs/sim_launch.log
  ```
- Xem nhật ký sự kiện đội xe qua API hoặc trang **Event Logs** trên Dashboard:
  ```bash
  curl -s http://127.0.0.1:15173/api/logs?limit=20
  ```

## 26. Restart system

Khởi động lại sạch các container thuộc dự án (không ảnh hưởng tới các dự án Docker khác):
```bash
make stop-sim
make restart
```

## 27. Stop system

Dừng tiến trình mô phỏng và dừng riêng các container của `warehouse_amr_system`:
```bash
make stop-sim
make down
```

## 28. Troubleshooting

Xem chi tiết tại [docs/TROUBLESHOOTING.md](./TROUBLESHOOTING.md) và [docs/GAZEBO_GUI_TROUBLESHOOTING.md](./GAZEBO_GUI_TROUBLESHOOTING.md). Một số kiểm tra nhanh phổ biến:
- **Gazebo GUI màn hình đen hoặc không mở cửa sổ:** Chạy `make check-gpu` -> đảm bảo chạy bằng `make demo-5-gui` (có `XAUTHORITY` và `docker/10_nvidia.json`). Nếu lỗi X11 auth, chạy `xhost +local:docker` trước khi chạy `make demo-5-gui`.
- **Xung đột cổng `18080`/`15173`:** Sửa `BACKEND_PORT`/`FRONTEND_PORT` trong `.env` và chạy `make restart`.
- **Dashboard báo `Simulation Offline`:** Chạy `make demo-5-gpu` (hoặc `make demo-5`) và đợi ~20–30 giây.
- **Lỗi thiếu `amr_interfaces`:** Chạy `make build-ros && docker compose --env-file .env -f docker/compose.yaml restart amr_backend`.
- **Kiểm tra nhanh toàn bộ test tự động:**
  ```bash
  make test
  ```

## 29. Gỡ bỏ riêng tài nguyên thuộc project

> **LƯU Ý AN TOÀN:** KHÔNG bao giờ dùng `docker system prune` hay `docker volume prune` nếu máy đang chạy các dự án Docker khác. Chỉ dùng lệnh bên dưới để xóa **duy nhất** container, network (`warehouse_amr_net`) và volume (`warehouse_amr_ros_*`) thuộc `warehouse_amr_system`:

```bash
make clean-project
```

*(Tùy chọn: nếu muốn xóa thêm riêng 2 Docker image của dự án này)*:
```bash
docker rmi warehouse_amr_system/ros2-jazzy:latest warehouse_amr_system/frontend:latest
```

## 30. Cập nhật phiên bản mới từ GitHub

```bash
cd Multi-Robot-System
make stop-sim
git pull --ff-only origin main
make build
make up
make build-ros
docker compose --env-file .env -f docker/compose.yaml restart amr_backend
```

---

> **Phạm vi kiểm chứng tài liệu cài đặt (Cập nhật Phase 7.1):** Toàn bộ chuỗi lệnh cài đặt đã được kiểm chứng thực tế bằng **clean `git clone` trong thư mục tạm cô lập** (`/tmp/warehouse_amr_clean_audit`, `COMPOSE_PROJECT_NAME=warehouse_amr_clean_audit`, `AMR_RESOURCE_PREFIX=warehouse_amr_clean_audit`, `AMR_ROS_DOMAIN_ID=88`, ports `18180`/`15273`) chạy song song trên ThinkPad P15 Gen 2 (Ubuntu 22.04.5 LTS, Docker 29.1.3, Compose 2.40.3): `make check-env`, `make up`, `make build-ros`, `make test` (`11 passed`), `make start-sim`, `make validate-tf` (`PASS`), `/api/health`, `make stop-sim`, và `make clean-project` đều PASS mà không đụng chạm các container đang chạy khác (`airport_guide_*`, `warehouse_amr_*`). **Chưa thực hiện kiểm chứng trên một máy vật lý thứ hai hoàn toàn trắng.**

---

## Phụ lục Phase 7.6 — Tách Gazebo Server/GUI & Cô lập `GZ_PARTITION`

Từ Phase 7.6, `warehouse_amr_system` đặt biến môi trường `GZ_PARTITION=${AMR_GZ_PARTITION:-warehouse_amr_77}` trong `docker/compose.yaml` và tách hoàn toàn tiến trình vật lý (`gz sim -r -s --headless-rendering`) khỏi cửa sổ giao diện (`gz sim -g --gui-config /workspace/config/gazebo/gui_balanced.config`):

```bash
make demo-5-gpu                    # Khởi chạy 5 robot + Gazebo Server (GPU EGL, sẵn sàng gắn GUI)
make gazebo-gui                    # Gắn Gazebo GUI quen thuộc (Entity Tree + Inspector) vào sim đang chạy
make gazebo-gui-stop               # Đóng CHỈ cửa sổ GUI mà không dừng mô phỏng hay mất đơn hàng
make demo-5-gui                    # Khởi chạy 5 robot kèm mở sẵn Gazebo GUI
make demo-5-gpu ENABLE_PEDESTRIAN=false  # Tùy chọn tắt vật cản động người đi bộ
```

Chi tiết kiến trúc & benchmark Headless vs GUI xem tại [docs/GAZEBO_GUI_GUIDE.md](./GAZEBO_GUI_GUIDE.md) và [docs/PHASE_7_6_REPORT.md](./PHASE_7_6_REPORT.md).

---

## Phụ lục Phase 7.8.1 — Lệnh Vận hành & Kiểm thử Thủ công Nhanh

Sau khi đã `make build` và `make build-ros` (biên dịch plugin C++ `amr_navigation::CorridorGraphPlanner` trong `amr_navigation`), người dùng có thể dùng trực tiếp bộ lệnh gọn không ép build lại ROS:

```bash
make run                  # Khởi chạy 5 robot GPU Headless (CorridorGraphPlanner + DWB + Precision Docking)
make gui                  # Gắn Gazebo 3D GUI vào sim đang chạy
make gui-stop             # Đóng CHỈ Gazebo GUI (sim & đơn hàng tiếp tục chạy)
make status               # Kiểm tra trạng thái robot, docking, đơn hàng, an toàn & CPU/RTF
make test-3               # Chạy kiểm thử nhanh 3 đơn (hoặc make test-5 / make test-10, thêm FRESH=1 để reset sạch)
make test-summary         # Xem tổng hợp các lần chạy thủ công (benchmarks/manual_runs/)
make reset-sim            # Reset sạch phiên mô phỏng 5 robot
make stop                 # Dừng CHỈ mô phỏng (container & Dashboard vẫn bật)
```

Hướng dẫn kiểm thử thủ công chi tiết xem tại [docs/MANUAL_TEST_GUIDE.md](./MANUAL_TEST_GUIDE.md) và báo cáo kỹ thuật tại [docs/PHASE_7_8_1_REPORT.md](./PHASE_7_8_1_REPORT.md).
