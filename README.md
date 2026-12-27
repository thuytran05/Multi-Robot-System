# Multi-Robot-System (`warehouse_amr_system`)

Nền tảng quản lý và tự hành đa robot AMR công nghiệp (**Nav2-Native Multi-Robot AMR System**) xây dựng trên **ROS 2 Jazzy + Gazebo Harmonic + Native Nav2 (`NavFn A*` + `MPPI`) + AMCL + EKF + FastAPI + React/TypeScript**, đóng gói cô lập hoàn toàn bằng **Docker Compose** (hỗ trợ tăng tốc **NVIDIA GPU Headless EGL** và **Gazebo 3D GUI**).

> **Tài liệu duy nhất:** File `README.md` này là tài liệu chính thức duy nhất bạn cần đọc để cài đặt từ máy hoàn toàn mới, vận hành hằng ngày, kiểm thử, xử lý sự cố và chuẩn bị triển khai lên robot thật.

---

## Mục lục

1. [Giới thiệu dự án](#1-giới-thiệu-dự-án)
2. [Kiến trúc hệ thống](#2-kiến-trúc-hệ-thống)
3. [Thông số hệ thống](#3-thông-số-hệ-thống)
4. [Yêu cầu máy tính](#4-yêu-cầu-máy-tính)
5. [Cài đặt từ máy hoàn toàn mới](#5-cài-đặt-từ-máy-hoàn-toàn-mới)
6. [Chạy dự án hằng ngày](#6-chạy-dự-án-hằng-ngày)
7. [Cập nhật phiên bản mới từ GitHub](#7-cập-nhật-phiên-bản-mới-từ-github)
8. [Hướng dẫn sử dụng Dashboard](#8-hướng-dẫn-sử-dụng-dashboard)
9. [Kiểm thử và đánh giá](#9-kiểm-thử-và-đánh-giá)
10. [Troubleshooting (Xử lý sự cố)](#10-troubleshooting-xử-lý-sự-cố)
11. [Cấu trúc thư mục & Chỉ dẫn tùy biến](#11-cấu-trúc-thư-mục--chỉ-dẫn-tùy-biến)
12. [Định hướng triển khai robot thật](#12-định-hướng-triển-khai-robot-thật)

---

## 1. Giới thiệu dự án

**Multi-Robot-System (`warehouse_amr_system`)** là nền tảng mô phỏng và điều phối đội robot tự hành (**AMR Fleet Management**) cho bài toán **kho phân loại hàng hóa tự động (Automated Sorting Warehouse)**.

- **Mục đích sử dụng:**
  - Mô phỏng trung thực về vật lý, cảm biến (LiDAR 2D, IMU, Encoder odometry, pin, tải hàng) và điều hướng đa robot trên cùng một bản đồ kho.
  - Phục vụ nghiên cứu, kiểm thử điều phối nhiệm vụ, quản lý trạm sạc/ô chờ, tránh vật cản động/tĩnh và vận hành qua giao diện trung tâm điều hành web (Web Dashboard).
- **Nguyên lý kiến trúc:** **Điều phối tập trung (Centralized Fleet Management) + Điều hướng tự chủ phân tán (Distributed Autonomous Navigation)**:
  - **Server** chỉ quản lý hàng đợi đơn hàng, phân công nhiệm vụ, pin, trạm sạc, ô chờ, khóa tài nguyên trạm và phục hồi tối thiểu khi xảy ra kẹt đối đầu.
  - **Mỗi robot** chạy độc lập hoàn toàn ROS 2 Navigation Stack thuần **Nav2** (`AMCL + EKF + NavFn A* + MPPI + Straight Reverse Docking + Safety Guard`), tự tìm đường trên bản đồ, tự né vật cản và báo cáo trạng thái về server.
- **Khả năng mở rộng sang robot thật:** Giao tiếp giữa mô phỏng và phần cứng thật dùng chung một bộ ROS 2 topics/TF (`cmd_vel`, `odom`, `scan`, `imu/data`, `joint_states`, `battery_state`, `tf`), định hướng trực tiếp cho robot differential-drive bánh xe `87 mm` dùng **Raspberry Pi + ESP32-S3 + micro-ROS + MPU6050 + YDLIDAR**.

---

## 2. Kiến trúc hệ thống

Ở chế độ vận hành mặc định (**Nav2-Native**), hệ thống **không khởi chạy Open-RMF** và **không sử dụng custom CorridorGraphPlanner**. Toàn bộ đường đi được lập trực tiếp bởi `nav2_navfn_planner::NavfnPlanner` (A\*) và thực thi tránh vật cản bởi `nav2_mppi_controller::MPPIController` trên từng robot.

*(Ghi chú: Mã nguồn Open-RMF cũ vẫn được lưu trữ trên nhánh `phase-7.8.2-rmf-archive` và có thể bật thủ công bằng cờ `ENABLE_RMF=true PLANNER_TYPE=corridor_graph` nếu cần mở rộng lên quy mô rất lớn trong tương lai.)*

```mermaid
flowchart TB
    subgraph UI["Tầng Giao diện & Giám sát"]
        FE["React / TypeScript Dashboard<br/>(Port 15173 · Light Theme · 60 FPS Canvas)"]
        BE["FastAPI REST + WebSocket 10 Hz<br/>(Port 18080 · 1 Hz System Resource Monitor)"]
        FE <-->|"REST / WebSocket"| BE
    end

    subgraph SERVER["Centralized Fleet Server (ROS 2 Jazzy · Domain ID 77)"]
        WMS["WMS Task Node<br/>(Seeded / Manual Orders)"]
        FM["Fleet Manager (amr_fleet_adapter)<br/>Nav2-Native Mode (RMF Off)"]
        TE["Task Engine<br/>(Priority Queue · Starvation Guard · Direct Continuation)"]
        RM["Station Resource Manager<br/>(OBB 2D · 6-State Chargers / Wait / Work Bays)"]
        CR["Minimal Conflict Recovery<br/>(Head-on Stall Yield Only)"]
        WMS --> FM
        FM --- TE
        FM --- RM
        FM --- CR
    end

    BE <-->|"/fleet/state_json & /fleet/control"| FM

    subgraph ROBOTS["Distributed Autonomous Robots (/robot_01 .. /robot_05)"]
        direction LR
        subgraph R1["Per-Robot Isolated ROS 2 Stack (/robot_XX/*)"]
            RA["Robot Agent<br/>(Safety Velocity Guard 360° · Watchdog · Battery)"]
            PD["Precision Docking Controller<br/>(Straight Reverse Docking ±4.5° · Undocking)"]
            NAV["Nav2 Stack<br/>(NavFn A* Global Planner · MPPI Local Controller<br/>Global/Local Costmap · Behavior Tree)"]
            LOC["Localization<br/>(robot_localization EKF + AMCL · Single TF Owner)"]
            RA --- PD
            RA <-->|"NavigateToPose / cmd_vel_nav"| NAV
            LOC -->|"TF map->odom->base_footprint"| NAV
            LOC -->|"Localized Pose"| RA
        end
    end

    FM <-->|"/robot_XX/agent_command & Telemetry & /plan & /optimal_trajectory"| RA

    subgraph SIM["Simulation Layer (Gazebo Harmonic 8.16.0)"]
        GZ["Gazebo Server (gz sim -r -s)<br/>36x24m Warehouse · 5 DiffDrive AMRs · GPU LiDAR · IMU · Pedestrian"]
        GUI["Attachable Gazebo 3D GUI (gz sim -g)<br/>(Mở/Đóng nóng bằng make gui / make gui-stop)"]
        GZ -.->|"GZ_PARTITION=warehouse_amr_77"| GUI
    end

    RA -->|"Guarded /robot_XX/cmd_vel"| GZ
    GZ -->|"/scan · /imu/data · /odom/unfiltered"| LOC
    GZ -->|"/scan · /odom"| RA
```

### Phân chia trách nhiệm rõ ràng

| Tầng | Thành phần | Nhiệm vụ chính |
| --- | --- | --- |
| **Central Fleet Server** | `amr_fleet_adapter`, `TaskEngine`, `StationResourceManager`, `wms_task_node` | Quản lý hàng đợi đơn hàng; phân công trực tiếp theo độ ưu tiên/khoảng cách/pin/tải; Direct Task Continuation (`SORTING -> NEXT INBOUND` không vòng về `WAIT`); cấp phát nguyên tử trạm sạc & ô chờ theo chiếm dụng vật lý OBB 2D; gửi 1 goal đích đầy đủ cho mỗi chặng; phục hồi tối thiểu khi 2 robot kẹt đối đầu; cung cấp snapshot 10 Hz cho Backend. **Không gửi vận tốc thô hay waypoint trung gian.** |
| **Per-Robot Autonomous Stack** | `EKF`, `AMCL`, `Nav2` (`NavFn A*` + `MPPI`), `amr_robot_agent`, `PrecisionDockingController` | Tự định vị trên static map (tuyệt đối **không dùng ground truth** làm đầu vào điều khiển); tự tính Global Path ngắn nhất tránh tường/kệ bằng `NavFn A*`; tự né vật cản động/tĩnh và robot khác bằng `MPPI` + Local Costmap + LiDAR; tự động Straight Undocking / Straight Reverse Docking căn thẳng trục trước khi lùi; tự kích hoạt phanh an toàn LiDAR 360° & heartbeat watchdog. |
| **Backend & Dashboard** | `backend/` (FastAPI) & `frontend/` (React/TS) | Cầu nối ROS 2 <-> HTTP/WebSocket; giám sát CPU/RAM/GPU/RTF tách biệt ở 1 Hz; trực quan hóa Live Map 60 FPS (Global Path + tùy chọn MPPI Local Trajectory), quản lý đơn hàng, pin/sạc, nhật ký sự kiện và công cụ kiểm thử. |

---

## 3. Thông số hệ thống

### 3.1. Quy mô kho & hạ tầng mô phỏng

| Hạng mục | Cấu hình mặc định (Phase 7.9) |
| --- | --- |
| **Số lượng robot tiêu chuẩn** | **5 robot Differential Drive** (`robot_01` .. `robot_05`, profile `standard_5`) + profile debug **1 robot** (`dev_1`) |
| **Bản đồ kho (`warehouse_large`)** | **`36.0 m × 24.0 m`**, độ phân giải static map `0.05 m/pixel`, 12 kệ hàng (3 hàng × 4 cột), 1 pallet tĩnh ngoài static map, 1 người đi bộ tuần tra (`pedestrian_large_01`) |
| **22 trạm chức năng (YAML-driven)** | **6 Inbound** (`INBOUND_1..6`, tường Tây `x=1.5`) · **8 Sorting** (`SORTING_A..H`, tường Đông `x=34.5`) · **3 Chargers** (`CHARGER_1..3`, hàng Bắc `y=22.8, x=8, 18, 28`, cách đều `10.0 m`) · **5 Waiting Bays** (`WAIT_1..5`, hàng Nam `y=1.2, x=6, 12, 18, 24, 30`, cách đều `6.0 m`, 5 robot spawn đúng tâm) |
| **Nền tảng ROS & Mô phỏng** | **ROS 2 Jazzy** · **Gazebo Harmonic 8.16.0** · **CycloneDDS** (`ROS_DOMAIN_ID=77`, bridge `warehouse_amr_net`) |
| **Navigation Stack** | **AMCL** + **`robot_localization` EKF** + **Nav2 `NavfnPlanner` (A\*)** + **`MPPIController` (DiffDrive)** + **Straight Reverse Docking (`±4.5°`)** |
| **Chế độ chạy mặc định** | Docker Compose cô lập (`warehouse_amr_system`), **NVIDIA GPU Headless EGL** (tự động fallback CPU nếu không có GPU), cổng `18080` (API) / `15173` (Dashboard) |

### 3.2. Thông số robot: Đã xác nhận vs Giả định mô phỏng (`diff_drive_profile.yaml`)

| Thông số | Giá trị | Trạng thái |
| --- | --- | --- |
| Kiểu truyền động | Differential Drive (2 bánh chủ động + bánh đỡ thụ động) | `CONFIRMED_SPEC` |
| Đường kính bánh xe (`wheel_diameter`) | `0.087 m` (`wheel_radius = 0.0435 m`) | `CONFIRMED_SPEC` |
| Phần cứng mục tiêu | Raspberry Pi + ESP32-S3 (micro-ROS) + MPU6050 + YDLIDAR | `CONFIRMED_SPEC` |
| Khoảng cách 2 bánh (`wheel_separation`) | `0.32 m` | `SIMULATION_ASSUMPTION` |
| Kích thước thân (`L × W × H`) / khối lượng | `0.42 m × 0.36 m × 0.14 m` / `7.50 kg` | `SIMULATION_ASSUMPTION` |
| Nav2 footprint / local inflation | `[[0.22,0.19],[0.22,-0.19],[-0.22,-0.19],[-0.22,0.19]]` / `0.42 m` | `SIMULATION_ASSUMPTION` |
| Vận tốc tối đa / gia tốc / phanh | `0.62 m/s` (MPPI `vx_max`) · `1.25 rad/s` · phanh `-1.0 m/s²` | `SIMULATION_ASSUMPTION` |
| LiDAR 2D mô phỏng (`gpu_lidar`) | 360°, `180` tia @ `8 Hz` (`5` robot), `range 0.18–10.0 m`, nhiễu `σ=0.015 m` | `SIMULATION_ASSUMPTION` |
| Pin mô phỏng | `24 V`, `240 Wh`, ngưỡng sạc `< 25%`, đầy `>= 95%` | `SIMULATION_ASSUMPTION` |

> Mọi tham số gắn nhãn `SIMULATION_ASSUMPTION` nằm tập trung tại `ros2_ws/src/amr_description/config/diff_drive_profile.yaml` và cần đo thực tế trước khi chạy trên robot vật lý (xem [Mục 12](#12-định-hướng-triển-khai-robot-thật)).

---

## 4. Yêu cầu máy tính

### 4.1. Cấu hình phần cứng

| Thành phần | Tối thiểu (1–5 robot headless / CPU) | Khuyến nghị (5 robot Gazebo mượt + GUI + Dashboard) |
| --- | --- | --- |
| **Hệ điều hành Host** | Ubuntu 22.04 LTS hoặc 24.04 LTS (x86_64) | Ubuntu 22.04 / 24.04 LTS (x86_64) |
| **CPU** | 4 cores / 8 threads | 8 cores / 16 threads (ví dụ Intel Core i7-11850H) |
| **RAM** | 16 GB | 32 GB (5 robot Nav2-Native dùng ~2.63 GiB RAM container) |
| **GPU** | Không bắt buộc (dùng chế độ CPU headless) | NVIDIA GPU >= 4 GB VRAM (ví dụ RTX A3000) + NVIDIA Driver + NVIDIA Container Toolkit |
| **Ổ cứng trống** | >= 20 GB | >= 30 GB SSD |

### 4.2. Phần mềm trên Host vs Phần mềm bên trong Docker

| Cài trực tiếp trên máy Host | Tự động đóng gói bên trong Docker (KHÔNG cần cài trên Host) |
| --- | --- |
| Git (`>= 2.34`), Make (`>= 4.3`), Python 3 (`>= 3.10`, dùng cho CLI `manual_test.py`), `curl` | Ubuntu 24.04 Noble |
| Docker Engine (`>= 24.0`) + Docker Compose Plugin v2 (`>= 2.20`) | ROS 2 Jazzy + CycloneDDS + `robot_localization` + AMCL + Nav2 (`NavFn`, `MPPI`) |
| *(Tùy chọn GPU)* NVIDIA Driver (`>= 535`) + NVIDIA Container Toolkit | Gazebo Harmonic 8.16.0 (`ros_gz_sim`, OGRE2 EGL/GLX) |
| Trình duyệt web (Chrome / Firefox / Edge) để mở Dashboard | Python FastAPI/Uvicorn, Node.js 22, Nginx, `pytest`, toàn bộ dependency ROS/Python/npm |

> **Lưu ý:** Bạn **không cần** cài ROS 2, Gazebo, Node.js hay các thư viện Python của backend lên máy host.

---

## 5. Cài đặt từ máy hoàn toàn mới

Quy trình dưới đây dành cho máy Ubuntu mới hoàn toàn chưa có mã nguồn. Toàn bộ lệnh đã được kiểm chứng thực tế và **chỉ thao tác cô lập trên project `warehouse_amr_system`**, không ảnh hưởng tới các Docker project khác trên máy.

### Bước 1: Cài Git và các công cụ cơ bản

```bash
sudo apt-get update
sudo apt-get install -y git make curl python3 ca-certificates gnupg
git --version && make --version && python3 --version
```

### Bước 2: Cài Docker Engine và Docker Compose v2 (nếu chưa có)

```bash
sudo install -m 0755 -d /etc/apt/keyrings
curl -fsSL https://download.docker.com/linux/ubuntu/gpg | sudo gpg --dearmor -o /etc/apt/keyrings/docker.gpg
sudo chmod a+r /etc/apt/keyrings/docker.gpg

echo \
  "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.gpg] https://download.docker.com/linux/ubuntu \
  $(. /etc/os-release && echo "$VERSION_CODENAME") stable" | \
  sudo tee /etc/apt/sources.list.d/docker.list > /dev/null

sudo apt-get update
sudo apt-get install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
```

### Bước 3: Cấu hình quyền sử dụng Docker không cần `sudo`

```bash
sudo usermod -aG docker "$USER"
newgrp docker
```

*(Nếu mở terminal mới sau đó vẫn báo permission denied, hãy đăng xuất và đăng nhập lại Ubuntu.)*

### Bước 4: Cài NVIDIA Container Toolkit (nếu máy có GPU NVIDIA)

> **Bỏ qua Bước 4** nếu máy bạn không có GPU NVIDIA (xem ghi chú CPU-only ở Bước 10).

Trước tiên đảm bảo đã cài NVIDIA Driver (`nvidia-smi` chạy bình thường), sau đó cài NVIDIA Container Toolkit:

```bash
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | \
  sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | \
  sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list

sudo apt-get update
sudo apt-get install -y nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```

### Bước 5: Kiểm tra Docker và GPU

```bash
docker --version && docker compose version && docker ps
# Nếu có GPU NVIDIA:
nvidia-smi
```

### Bước 6–7: Clone repository và vào thư mục dự án

```bash
git clone https://github.com/thuytran05/Multi-Robot-System.git
cd Multi-Robot-System
```

### Bước 8: Tạo file cấu hình môi trường `.env` và kiểm tra máy host

```bash
make init
make check-env
make check-gpu
```

*(Mặc định `.env` dùng `COMPOSE_PROJECT_NAME=warehouse_amr_system`, `ROS_DOMAIN_ID=77`, cổng Backend `18080`, Dashboard `15173`. Nếu cổng bị trùng với dịch vụ khác, hãy sửa trong `.env`.)*

### Bước 9: Build Docker images

```bash
make build
```

*(Lần đầu tải image ROS 2 Jazzy + Gazebo Harmonic + Nav2 + Frontend, mất khoảng 5–10 phút tùy đường truyền mạng.)*

### Bước 10: Khởi động container nền

- **Máy có NVIDIA GPU (khuyến nghị — tự động fallback về CPU nếu không thấy GPU):**
  ```bash
  make up-gpu
  ```
- **Máy chỉ có CPU (CPU-only, không có GPU NVIDIA):**
  ```bash
  make up
  ```

### Bước 11: Build ROS 2 workspace (10 packages)

```bash
make build-ros
docker compose --env-file .env -f docker/compose.yaml restart amr_backend
```

### Bước 12: Build Frontend Dashboard (nếu cần cập nhật mới nhất)

```bash
make build-frontend
```

### Bước 13: Khởi động mô phỏng 5 robot (Nav2-Native mặc định)

```bash
make run
```

*(Với máy CPU-only đã chạy `make up` ở Bước 10, `make run` sẽ phát hiện container đang chạy và khởi chạy trực tiếp mô phỏng 5 robot trên container hiện có.)*

### Bước 14: Đợi ~20 giây và kiểm tra trạng thái hệ thống

```bash
make status
```

Khi thấy `Live=True | Mode=Nav2-Native`, `Planner=navfn | Ctrl=mppi`, `RTF: ~1.0` và đủ `robot_01..05` trạng thái `IDLE` tại `WAIT_1..5` là hệ thống đã sẵn sàng.

### Bước 15: Mở Web Dashboard

Mở trình duyệt truy cập:
- **AMR Fleet Control Center (Dashboard):** `http://127.0.0.1:15173`
- **Backend REST API Docs (Swagger):** `http://127.0.0.1:18080/docs`

### Bước 16: Mở cửa sổ Gazebo 3D GUI (tùy chọn, máy có màn hình X11/NVIDIA)

```bash
xhost +local:docker
make gui
```

Khi không cần xem 3D nữa, đóng chỉ cửa sổ GUI mà **không làm dừng mô phỏng hay đơn hàng**:

```bash
make gui-stop
```

### Bước 17: Tạo đơn hàng đầu tiên

Bạn có thể tạo đơn bằng một trong hai cách:
- **Qua CLI:**
  ```bash
  make test-3
  ```
- **Qua Dashboard:** Mở `http://127.0.0.1:15173` -> trang **Overview** (mở mục **Testing Tools** và bấm `+1 Task` hoặc `+3 Tasks`) hoặc trang **Task Management** -> chọn trạm `INBOUND_*` -> `SORTING_*` -> bấm **Dispatch Task**.

Khi dùng xong, dừng tiến trình mô phỏng để giải phóng CPU/GPU:

```bash
make stop-sim
```

---

## 6. Chạy dự án hằng ngày

### Bảng lệnh vận hành chính

| Lệnh | Chức năng |
| --- | --- |
| `make run` | Khởi chạy nhanh 5 robot Nav2-Native (`NavFn A* + MPPI`, không ép rebuild ROS) |
| `make status` | Xem nhanh trạng thái 5 robot, vị trí, pin, docking, đơn hàng, an toàn & CPU/RTF |
| `make gui` | Gắn cửa sổ Gazebo 3D GUI quen thuộc vào mô phỏng đang chạy (không restart sim) |
| `make gui-stop` | Đóng **chỉ** cửa sổ Gazebo GUI (vật lý, robot, đơn hàng & Dashboard tiếp tục chạy) |
| `make test-3` | Bơm và theo dõi 3 đơn hàng trên phiên mô phỏng đang chạy (`FRESH=1` để reset sạch trước) |
| `make test-5` | Bơm và theo dõi 5 đơn hàng (`make test-5 TASK_SEED=101` để đổi seed) |
| `make test-10` | Bơm và theo dõi 10 đơn hàng |
| `make test-summary` | Xem bảng tóm tắt các phiên kiểm thử thủ công gần đây (`benchmarks/manual_runs/`) |
| `make reset-sim` | Dừng sạch và khởi động lại phiên mô phỏng 5 robot mới từ trạng thái ban đầu |
| `make stop-sim` | Dừng **chỉ** các tiến trình mô phỏng ROS/Gazebo (giữ container & Dashboard đang bật) |
| `make logs` | Xem log trực tiếp của các container `warehouse_amr_*` |
| `make down` | Dừng mô phỏng và tắt toàn bộ container thuộc project `warehouse_amr_system` |

### Ví dụ luồng làm việc hằng ngày (copy-paste)

```bash
# Bắt đầu phiên làm việc
make run
make status
make gui          # (tùy chọn) xem 3D trong Gazebo

# Thử nghiệm đơn hàng
make test-5
make test-summary

# Đóng GUI để tiết kiệm CPU, tiếp tục xem trên Dashboard
make gui-stop

# Kết thúc phiên làm việc (bắt buộc dừng mô phỏng để giải phóng tài nguyên)
make stop-sim
# Hoặc tắt toàn bộ Docker containers của riêng dự án này:
make down
```

### Phân biệt rõ 4 thao tác dừng / khởi động lại

| Thao tác | Lệnh | Ảnh hưởng tới Gazebo Physics & Đơn hàng | Ảnh hưởng tới Docker Containers |
| --- | --- | --- | --- |
| **Đóng Gazebo GUI** | `make gui-stop` | **Không ảnh hưởng** — robot & đơn vẫn chạy | Giữ nguyên |
| **Dừng mô phỏng** | `make stop-sim` (hoặc `make stop`) | Dừng hoàn toàn Gazebo, Nav2, AMCL, Fleet Adapter | **Giữ container chạy** (khởi động lại cực nhanh bằng `make run`) |
| **Reset phiên mô phỏng** | `make reset-sim` | Xóa phiên cũ, spawn mới 5 robot tại `WAIT_1..5`, reset đơn về 0 | Giữ container chạy |
| **Dừng toàn bộ Docker project** | `make down` | Dừng mô phỏng | Tắt 3 container `warehouse_amr_{ros,backend,frontend}` (không chạm dự án khác) |

### Khi nào cần build lại vs không cần?

- **Không cần build lại:** Chạy lại hằng ngày (`make run`), đổi seed (`TASK_SEED=...`), sửa file YAML trong `config/` (chỉ cần `make reset-sim`), hoặc chạy các lệnh `make test-*`.
- **Chỉ cần `make build-ros`:** Khi bạn sửa mã C++ hoặc Python trong `ros2_ws/src/` (sau đó restart backend nếu sửa `amr_interfaces`).
- **Chỉ cần `make build-frontend`:** Khi bạn sửa mã React/TypeScript trong `frontend/src/`.
- **Chỉ cần `make build`:** Khi cài lần đầu hoặc có thay đổi trong `docker/*.Dockerfile`.

---

## 7. Cập nhật phiên bản mới từ GitHub

Dành cho máy đã cài đặt dự án sẵn — **không cần rebuild toàn bộ Docker images** nếu `docker/` không đổi:

```bash
cd Multi-Robot-System

# 1. Dừng mô phỏng đang chạy (nếu có) và kiểm tra trạng thái Git
make stop-sim
git status

# 2. Kéo phiên bản mới nhất từ GitHub
git pull --ff-only origin main

# 3. Kiểm tra commit hiện tại và xem nhóm file nào thay đổi
git log -n 3 --oneline
```

Sau đó chỉ build lại đúng thành phần có thay đổi:

```bash
# Nếu có thay đổi trong ros2_ws/:
make build-ros

# Nếu có thay đổi trong backend/:
docker compose --env-file .env -f docker/compose.yaml restart amr_backend

# Nếu có thay đổi trong frontend/:
make build-frontend

# Chỉ chạy nếu có thay đổi trong docker/:
# make build && make up-gpu
```

Khởi chạy và kiểm tra lại:

```bash
make run && sleep 20 && make status
```

---

## 8. Hướng dẫn sử dụng Dashboard

Truy cập **`http://127.0.0.1:15173`** (giao diện **Industrial Light Theme**, 60 FPS Canvas 2D, 9 trang điều hành):

![Dashboard Live Map Nav2-Native](./docs/assets/dashboard_phase79_nav2_native.png)

### Các thành phần chính trên Dashboard

1. **Overview & Testing Tools:**
   - 5 thẻ KPI tổng quan: Robot hoạt động, Đơn hoàn thành, Đơn đang chạy/chờ, Xung đột & va chạm, CPU/RAM trung bình 10 giây.
   - Bản đồ Live Map thu gọn + nhật ký sự kiện gần nhất.
   - Bảng **Testing Tools** (gập gọn mặc định): bấm để mở và tạo nhanh `+1 / +3 / +5 / +10 Tasks`, đổi seed, xuất báo cáo JSON, hoặc reset phiên làm việc.
   - Biểu đồ **System Resources 1 Hz** (`5m / 15m / 30m`) tách biệt CPU Host và CPU riêng của Project.
2. **Live Map (Bản đồ trực tiếp):**
   - **Global Path (mặc định BẬT):** Đường nét liền màu riêng cho từng robot lấy trực tiếp từ `/<ns>/plan` của `NavFn A*`, cắt mượt theo vị trí robot và hiển thị vòng tâm **Target** tại đích nhiệm vụ.
   - **Local Trajectory (mặc định TẮT):** Bật lên để quan sát đường quỹ đạo né vật cản cục bộ thực tế của **MPPI** (`/<ns>/optimal_trajectory`, nét đứt màu cam).
   - **Selected Only:** Click chọn 1 robot bất kỳ rồi bật nút này để cô lập chỉ đường đi của robot đó.
   - **Tương tác bản đồ:** Cuộn chuột trực tiếp trên vùng bản đồ để Zoom theo vị trí con trỏ (không làm cuộn trang web), kéo chuột để Pan, bấm **Fit** để căn lại toàn kho. Di chuột vào robot hoặc trạm sạc để xem tooltip chi tiết.
   - **Màu sắc 4 loại trạm chuẩn hóa:** `INBOUND` (xanh dương, Tây), `SORTING` (xanh lá, Đông), `⚡ CHARGER` (cam vàng cố định mọi trạng thái, hàng Bắc), `WAIT` (xám, hàng Nam).
   - **Selected Robot Inspector (cột phải):** Xem vị trí, vận tốc, pin, nhiệm vụ, `Global Planner: NavfnPlanner (A*)`, `Controller: MPPI`, trạng thái `Docking State (Δp, Δψ)`, lý do `Diagnostic Reason`, cùng các nút điều khiển nhanh **Stop/Resume Robot (SW)** và **⚡ Send to Charger**.
3. **Robot Management:** Bảng trạng thái 5 robot (`IDLE`, `NAVIGATING`, `DOCKING`, `ALIGNING`, `UNDOCKING`, `PICKING_UP`, `DROPPING_OFF`, `CHARGING`, `SAFE_STOP`, `FAULT`), pin, tốc độ, nút **Stop / Resume**, **Charge**, và **Test 20%** (mô phỏng pin thấp để kiểm thử chu kỳ tự động sạc).
4. **Task Management:** Form tạo đơn thủ công (`INBOUND_* -> SORTING_*`, độ ưu tiên `P1–P4`, mã kiện hàng), bật/tắt **Auto WMS** (sinh đơn tự động theo chu kỳ và seed), quản lý hàng đợi đơn hàng (**Pause / Resume / Cancel**).
5. **Traffic Management:** Hiển thị kiến trúc đang chạy (`NavFn A* + MPPI`, `Nav2-Native`), số xung đột/va chạm/deadlock, trạng thái chiếm dụng trạm sạc/ô chờ và chiếm dụng vật lý OBB của 14 trạm hàng (`INBOUND`/`SORTING`).
6. **Charging Management:** Hiển thị 3 trạm sạc (`CHARGER_1..3`) theo đủ 6 trạng thái (`AVAILABLE`, `RESERVED`, `OCCUPIED`, `CHARGING`, `VACATING`, `BLOCKED`), hàng đợi sạc (`Charging Queue`), điều khiển gửi sạc cho từng robot và trạng thái 5 ô chờ (`WAIT_1..5`).
7. **Analytics, Event Logs & Settings:** Biểu đồ tài nguyên 1 Hz, thống kê quãng đường có tải/không tải từng robot, lọc sự kiện theo danh mục (`TASK`, `TRAFFIC`, `CHARGING`, `DOCKING`, `SAFETY`, `SYSTEM`), và cấu hình hệ thống đang chạy (có cảnh báo rõ **Software Stop ≠ Hardware E-Stop**).

### Giao diện Gazebo 3D GUI (`make gui`)

![Gazebo Harmonic 3D GUI](./docs/assets/gazebo_gui_3d.png)

---

## 9. Kiểm thử và đánh giá

### 9.1. Các lệnh kiểm thử có sẵn

```bash
# 1. Chạy toàn bộ bộ Unit Tests tự động (Python pytest + Frontend TypeScript — không cần chạy Gazebo)
make test

# 2. Chạy kiểm thử chức năng trực tiếp trên mô phỏng (Scripts tự động dừng mô phỏng `make stop-sim` khi xong!)
make validate                                        # Chạy đủ Phase 7.9 Tests A–E
make validate-keep-right                             # Chạy kiểm thử né tránh Keep-Right MPPI (Tests A–D)
python3 -u scripts/run_phase79_validation.py A       # Chỉ chạy Test A (Native Nav2 & 0 RMF)
python3 -u scripts/run_phase79_validation.py B       # Chỉ chạy Test B (Né vật cản vật lý)
python3 -u scripts/run_phase79_validation.py C       # Chỉ chạy Test C (Tránh xung đột 2 robot)
python3 -u scripts/run_phase79_validation.py D       # Chỉ chạy Test D (Sạc, Docking & Direct Continuation)
python3 -u scripts/run_phase79_validation.py E       # Chỉ chạy Test E (E2E 5 robot / 5 đơn)

# 3. Kiểm thử thủ công trên phiên mô phỏng đang chạy (không tự dừng phiên của bạn)
make test-3        # Tạo 3 đơn hàng & lưu báo cáo JSON vào benchmarks/manual_runs/
make test-5        # Tạo 5 đơn hàng (thêm FRESH=1 để reset sạch trước khi chạy)
make test-10       # Tạo 10 đơn hàng
make test-summary  # Xem bảng tổng hợp các phiên kiểm thử thủ công gần nhất

# 4. Kiểm tra TF Single-Owner (khi mô phỏng đang chạy)
make validate-tf FLEET_PROFILE=standard_5
```

### 9.2. Tóm tắt kết quả Phase 7.9 đã kiểm chứng

Nguồn dữ liệu đo gốc: **`benchmarks/results/phase79_validation.json`** (chạy trên ThinkPad P15 Gen 2 — Intel Core i7-11850H, 32 GB RAM, NVIDIA RTX A3000 Laptop GPU, Docker GPU Headless).

| Hạng mục kiểm thử | Kết quả | Chỉ số thực đo từ `phase79_validation.json` |
| --- | --- | --- |
| **Unit Tests (`make test`)** | **`PASS`** | **`53 / 53 PASS`** (`43` Python pytest gồm `test_keep_right.py` + `10` TypeScript path projection tests) |
| **Test A — Native Nav2** | **`PASS`** | **`rmf_nodes = 0`**, **`rmf_topics = 0`**, `NavfnPlanner (A*)` + `MPPIController`, tới `CHARGER_1` trong `62.4 s` (`118` mẫu `/plan`) |
| **Test B — Obstacle Avoidance** | **`PASS`** | Thùng hàng vật lý `0.42×0.42 m` ngoài static map tại `(25.5, 11.8)`: né lệch **`0.743 m`**, `min_obs_dist = 0.724 m`, **`0` va chạm**, tới `CHARGER_3` trong `60.6 s` |
| **Test C — Multi-Robot Conflict** | **`PASS`** | 2 robot giao cắt tâm kho đồng thời: cả 2 tới đích trong `88.6 s`, **`0` va chạm**, **`0` deadlock**, `min_pair_dist = 0.459 m`, `min_obb = +0.002 m` |
| **Test D — Task, Charging, Docking & Continuation** | **`PASS`** | 2 robot sạc ở 2 trạm độc lập (`CHARGER_3` & `CHARGER_1`, không trùng); `robot_03` chạy 2 đơn nối tiếp **`went_to_wait_between = False`**, `4/4` dockings verified (`max_rev_cross = 0.047 m`, `max_rev_yaw = 3.50°`), `574` mẫu MPPI `optimal_trajectory` |
| **Test E — Final E2E 5 Robot / 5 Đơn** | **`PASS`** | **`5/5` trong `174.7 s`** (**`103.0 tasks/hr`**), `pending=0`, `active=0`, `314.27 m`, `14` goals, **`0` unnecessary stops**, **`10/10` work dockings verified** (`max_pos = 0.073 m`, `max_yaw = 2.15°`), **`0` va chạm**, **`0` deadlock**, **`min_obb_clearance = +1.307 m`**, `Host CPU 42.6%`, **`Project CPU 38.3%`**, **`Project RAM 2.63 GiB`** (`docker stats`), **`RTF = 0.999`** |
| **Dashboard Visual Audit (`15173`)** | **`PASS`** | `0` JS console errors, `0` failed HTTP requests, wheel zoom `0 px` page scroll |
| **Tự động dừng mô phỏng (`make stop-sim`)** | **`PASS`** | `post_cleanup_sim_processes = 0` trong `warehouse_amr_ros` |

### 9.3. Cơ chế né tránh ngược chiều Keep-Right trong Nav2 MPPI (`KeepRightCritic`)

Hệ thống tích hợp trực tiếp plugin C++ **`amr_navigation::KeepRightCritic`** (`mppi::critics::CriticFunction`) vào `FollowPath` của Nav2 MPPI trên từng robot, kết hợp Behavior Tree `nav2_to_pose_keep_right.xml` (`RateController hz=0.25`) để tránh replan Global Path giật cục khi đang né cục bộ:

- **Ego-centric Keep Right (không dùng ground truth Gazebo):** Đọc pose/vận tốc đã định vị (AMCL + EKF) từ `/fleet/robot_telemetry`, biến đổi về frame `local_costmap` qua TF, tính vector bên phải theo hướng di chuyển của chính từng robot (`Đông -> Nam`, `Tây -> Bắc`, `Bắc -> Đông`, `Nam -> Tây`).
- **Ưu tiên mềm trong MPPI + Hysteresis chống dao động:** Chỉ áp dụng chi phí mềm (`right_side_preference_weight`, `peer_repulsion_weight`) khi phát hiện robot ngược chiều trong `detection_distance` và `time_to_collision_threshold`; giữ hướng né đã chọn (`commit_hysteresis_s`) tới khi vượt qua `avoidance_release_distance`. Ràng buộc an toàn (`CostCritic`, `ConstraintCritic`) luôn có độ ưu tiên cao hơn.
- **Xử lý tình huống biên:** Tự động đo độ rộng hành lang & vật cản bên phải từ `local_costmap` — trong hành lang hẹp `1.4 m` (`< minimum_passing_clearance`) tắt ép né phải và để cơ chế nhường đường `YIELD_RECOVERY` giải quyết; nếu bên phải bị chắn vật cản sẽ tự động chuyển hướng né an toàn khác; tự động vô hiệu hóa khi đang docking/undocking hoặc vào gần đích (`< goal_disable_distance`).
- **Cấu hình YAML:** Toàn bộ tham số nằm trong `ros2_ws/src/amr_navigation/config/keep_right_params.yaml` (`keep_right_enabled`, `detection_distance`, `head_on_angle_threshold`, `time_to_collision_threshold`, `right_side_preference_weight`, `minimum_passing_clearance`, `avoidance_release_distance`, `commit_hysteresis_s`, `goal_disable_distance`).

**Kết quả kiểm thử thực đo (`make validate-keep-right` -> `benchmarks/results/keep_right_validation.json`):**

| Bài kiểm thử | Kết quả | Chỉ số thực đo |
| --- | --- | --- |
| **Plugin load** | **`PASS`** | `KeepRightCritic` nạp trên cả `5/5` robot (`/<ns>/keep_right_status`) |
| **Test A — Hành lang rộng `2.6 m` ngược chiều** | **`PASS`** | `robot_01` (Đông) né Nam `y=8.341 m`, `robot_02` (Tây) né Bắc `y=9.698 m`, `min_obb_clearance = 0.643 m`, **`0` va chạm**, **`0` side flips**, **`0` dừng thừa**, giải quyết trong `8.4 s` |
| **Test B — Hành lang hẹp `1.4 m` ngược chiều** | **`PASS`** | Critic nhận diện `NARROW_CORRIDOR_YIELD`, nhường đường sạch không deadlock, `min_obb_clearance = 0.159 m`, **`0` va chạm**, **`0` deadlock** |
| **Test C — Hành lang rộng, bên phải bị chắn thùng hàng** | **`PASS`** | `robot_01` phát hiện vật cản phải (`RIGHT_BLOCKED_FALLBACK_LEFT`), tránh sang trái an toàn (`min_crate_obb = 0.437 m`, `min_pair_obb = 0.250 m`), **`0` va chạm**, **`0` dừng thừa** |
| **Test D — Tích hợp 5 robot / 5 đơn hàng** | **`PASS`** | **`5/5` hoàn thành** (`191.7 s`), **`0` va chạm**, **`0` deadlock**, **`0` side flips**, **`0` dừng thừa >=3s**, `9` kích hoạt Keep-Right, `Host CPU 42.4%`, `Project CPU 37.6%`, **`RTF = 1.000`**, `remaining_sim_processes = 0` |

### 9.4. Giới hạn cần lưu ý (Trung thực)

- **Không tuyên bố an toàn tuyệt đối:** Kết quả `0` va chạm và `0` deadlock là kết quả ghi nhận trong các bài kiểm thử mô phỏng hiện tại (không bảo đảm tuyệt đối cho mọi tình huống biên hay môi trường thực tế). Trong Test D (5 robot đa tuyến) và Test C Phase 7.9 (giao cắt tự do), khoảng cách OBB tối thiểu có lúc xuống sát `0.019 m` (Test D) / `0.002 m` (Phase 7.9 Test C) tại điểm rẽ chật dù không xảy ra va chạm.
- Trường `project_ram_mb` từ endpoint `/api/resources` có thể trả `null` trong container tùy cấu hình cgroup; mức RAM thực tế đo qua `docker stats --no-stream` là `2.63 GiB`.
- Kiểm thử clean checkout được xác minh trên cùng máy phát triển (có tái sử dụng Docker image cache), chưa kiểm thử vật lý trên một máy tính thứ hai hoàn toàn tách biệt.

---

## 10. Troubleshooting (Xử lý sự cố)

| # | Vấn đề | Dấu hiệu | Nguyên nhân thường gặp | Lệnh kiểm tra | Cách xử lý |
| --- | --- | --- | --- | --- | --- |
| 1 | **Docker không khởi động** | `Cannot connect to the Docker daemon` | Service `docker` chưa chạy | `systemctl status docker` | `sudo systemctl enable --now docker` |
| 2 | **Permission denied Docker** | `permission denied while trying to connect to the Docker daemon socket` | User chưa thuộc nhóm `docker` | `groups` | `sudo usermod -aG docker "$USER" && newgrp docker` (hoặc đăng nhập lại) |
| 3 | **GPU không được nhận diện** | `nvidia-smi` lỗi hoặc `make check-gpu` báo thiếu runtime `nvidia` | Thiếu NVIDIA Driver hoặc chưa cài NVIDIA Container Toolkit; hoặc lỗi NVML sau sleep/reboot | `nvidia-smi && docker info \| grep -i nvidia` | Làm Bước 4 (cài toolkit) hoặc recreate container: `docker compose --env-file .env -f docker/compose.yaml -f docker/compose.gpu.yaml up -d --force-recreate --no-deps amr_ros`; nếu không có GPU dùng `make up` |
| 4 | **Gazebo GUI màn hình đen** | Mở `make gui` thấy khung đen, không thấy kho 3D | Chưa mount `docker/10_nvidia.json` / thiếu NVIDIA GLX / thiếu quyền X11 | `make check-gpu` & `cat benchmarks/logs/gazebo_gui.log` | Chạy `xhost +local:docker`, khởi động lại container bằng `make up-gpu`, chạy lại `make run && make gui` |
| 5 | **Gazebo GUI không hiển thị cửa sổ** | `cannot connect to X server` trong log | Biến `DISPLAY` / `XAUTHORITY` chưa đúng hoặc chưa cấp `xhost` | `echo "$DISPLAY" "$XAUTHORITY"` | Chạy `xhost +local:docker` rồi `make gui`; nếu vẫn lỗi kiểm tra `benchmarks/logs/gazebo_gui.log` |
| 6 | **Dashboard không kết nối / `STANDBY`** | Web hiển thị `Simulation Offline` hoặc `RECONNECTING` | Container backend tắt hoặc chưa chạy `make run` | `curl -s http://127.0.0.1:18080/api/health` & `make status` | Chạy `make up-gpu` rồi `make run`, đợi ~20 giây và kiểm tra `make status` |
| 7 | **Robot không nhận đơn** | Đơn ở trạng thái `PENDING` kéo dài | Robot đang bị `SOFTWARE_STOP`, pin `< 25%`, trạm đích/lấy hàng đang có robot khác chiếm OBB, hoặc chưa có TF | `make status` & xem mục `Diagnostic Reason` trên Dashboard | Bấm **Resume Fleet** nếu đang stop; đợi trạm trống; kiểm tra `make validate-tf` |
| 8 | **Robot bị kẹt giữa đường** | Robot dừng lâu trước vật cản hoặc robot khác | Vật cản chắn toàn bộ hành lang hoặc kẹt đối đầu | `make status` & xem `benchmarks/logs/sim_launch.log` | Hệ thống tự kích hoạt `YIELD_RECOVERY` sau `4 s` kẹt đối đầu; nếu kẹt do vật cản cố định/lỗi, có thể dùng **Stop / Resume Robot** hoặc `make reset-sim` |
| 9 | **Nav2 không hoạt động** | Robot `IDLE`, gửi đơn không chạy, `NAV2_UNAVAILABLE` | `ros2_ws` chưa build hoặc node Nav2 đang khởi động (mất ~15–20 s sau `make run`) | `docker exec warehouse_amr_ros bash -c "source /opt/ros/jazzy/setup.bash && ros2 node list \| grep bt_navigator"` | Đợi 20 s sau `make run`; nếu vẫn thiếu chạy `make stop-sim && make build-ros && make run` |
| 10 | **ROS TF lỗi** | `NO TF` trên Dashboard hoặc `validate-tf` FAIL | Gazebo/AMCL chưa khởi động xong hoặc xung đột `ROS_DOMAIN_ID` | `make validate-tf FLEET_PROFILE=standard_5` | Đợi 15–20 s sau `make run` rồi chạy lại `make validate-tf`; xác nhận không trùng `ROS_DOMAIN_ID` trong `.env` |
| 11 | **Port bị trùng** | `Bind for 127.0.0.1:18080 failed: port is already allocated` | Ứng dụng khác trên máy đang dùng `18080` hoặc `15173` | `ss -tulpn \| grep -E '18080\|15173'` | Sửa `BACKEND_PORT` / `FRONTEND_PORT` trong `.env` sang cổng trống rồi chạy `make restart` |
| 12 | **CPU quá cao (~90–100%)** | Máy nóng, quạt kêu lớn, `RTF < 0.8` | Đang mở đồng thời Gazebo GUI chất lượng cao hoặc chạy chế độ CPU software rendering | `make status` & `docker stats --no-stream` | Đóng Gazebo GUI (`make gui-stop`), dùng GPU headless (`make up-gpu`), hoặc chuyển controller sang nhẹ hơn (`make run CONTROLLER_TYPE=dwb`) |
| 13 | **Mô phỏng chưa dừng hẳn** | `make run` báo trùng node hoặc CPU vẫn cao sau khi đóng terminal | Tiến trình Gazebo/Nav2 cũ chưa thoát hết | `docker exec warehouse_amr_ros ps -eo pid,args \| grep -E 'gz sim\|nav2\|fleet_adapter'` | Chạy `make stop-sim` (an toàn, chỉ dừng tiến trình bên trong `warehouse_amr_ros`) |
| 14 | **Lo ngại xung đột Docker project khác** | Trên máy có dự án ROS/Docker khác đang chạy (ví dụ `airport_guide_*`) | Dùng sai lệnh prune/stop toàn cục hoặc trùng cổng/`ROS_DOMAIN_ID` | `docker ps` | **Tuyệt đối không** dùng `docker system prune` hay `docker stop $(docker ps -q)`. Chỉ dùng `make stop-sim`, `make down`, hoặc `make clean-project` (đã giới hạn nghiêm ngặt trong `COMPOSE_PROJECT_NAME=warehouse_amr_system`, mạng `warehouse_amr_net`, `ROS_DOMAIN_ID=77`) |

---

## 11. Cấu trúc thư mục & Chỉ dẫn tùy biến

```text
Multi-Robot-System/
├── Makefile                        # Toàn bộ lệnh vận hành, build, GUI, test & dọn dẹp
├── .env.example                    # Mẫu biến môi trường cô lập (ports, ROS_DOMAIN_ID, defaults)
├── README.md                       # Tài liệu chính thức duy nhất cho người dùng
├── docker/                         # Dockerfile (ROS 2 Jazzy + Frontend) & compose.{yaml,gpu.yaml,gui.yaml}
├── config/
│   ├── warehouse/                  # Single Source of Truth bản đồ kho & 22 trạm (warehouse_large_layout.yaml)
│   ├── fleet/                      # Profile đội xe (standard_5.yaml, dev_1.yaml, standard_5_charge_test.yaml)
│   ├── gazebo/                     # Cấu hình Gazebo GUI (gui_balanced.config, gui_high.config)
│   ├── rmf/                        # Cấu hình CycloneDDS (cyclonedds.xml) & legacy RMF configs
│   └── hardware_templates/         # 6 file template cấu hình phần cứng thật (Phase 8–9)
├── ros2_ws/src/
│   ├── amr_description/            # URDF/Xacro & thông số động học diff_drive_profile.yaml
│   ├── amr_simulation/             # World SDF, static map PGM/YAML, pedestrian controller
│   ├── amr_localization/           # Cấu hình & launch AMCL + robot_localization EKF
│   ├── amr_navigation/             # Cấu hình & launch Nav2 (NavFn A*, MPPI, costmap, BT)
│   ├── amr_robot_agent/            # RobotAgent (Safety Guard 360°, Watchdog) & Straight Reverse Docking
│   ├── amr_fleet_adapter/          # Nav2-Native Fleet Manager, StationResourceManager (OBB 2D)
│   ├── amr_task_manager/           # TaskEngine (priority queue, starvation, WMS generator)
│   ├── amr_bringup/                # Master launch (warehouse_system.launch.py, single_robot.launch.py)
│   ├── amr_interfaces/             # Custom ROS 2 msgs/srvs (RobotTelemetry, TrafficState, FleetControl)
│   └── amr_hardware/               # Launch template cho robot thật (chưa chạy thực tế)
├── backend/                        # FastAPI REST + WebSocket 10 Hz + 1 Hz SystemResourceMonitor
├── frontend/                       # React + TypeScript + Tailwind + 60 FPS LiveMapCanvas
├── scripts/                        # 9 script vận hành, kiểm tra môi trường/GPU/TF, GUI & validation
├── tests/                          # Bộ Unit Tests tự động (make test: 49/49 PASS)
├── benchmarks/results/             # Dữ liệu đo kiểm JSON gốc (phase79_validation.json, ...)
└── docs/assets/                    # Hình ảnh minh họa cho README.md
```

### Chỉ dẫn nhanh: Muốn sửa gì -> Mở file nào?

| Bạn muốn thay đổi | File cần chỉnh sửa | Lưu ý sau khi sửa |
| --- | --- | --- |
| **Đổi bản đồ / kệ hàng / kích thước kho** | `config/warehouse/warehouse_large_layout.yaml` | Chạy `python3 scripts/generate_warehouse_assets.py --layout config/warehouse/warehouse_large_layout.yaml --prefix warehouse_large`, sau đó `make reset-sim` |
| **Thay đổi vị trí hoặc số lượng trạm** | `config/warehouse/warehouse_large_layout.yaml` & `config/fleet/standard_5.yaml` (nếu đổi `WAIT_*`) | Chạy lại `generate_warehouse_assets.py` -> `make test` -> `make reset-sim` |
| **Thay đổi kích thước robot / bánh xe (`87 mm`)** | `ros2_ws/src/amr_description/config/diff_drive_profile.yaml` & `urdf/amr_diff_drive.urdf.xacro` | Cập nhật `footprint` tương ứng trong `nav2_params_template.yaml`, chạy `make build-ros` |
| **Điều chỉnh Nav2 (`NavFn A*`, `MPPI`, costmap)** | `ros2_ws/src/amr_navigation/launch/navigation.launch.py` & `config/nav2_params_template.yaml` | Chạy `make build-ros` -> `make reset-sim` |
| **Sửa logic docking lùi thẳng / an toàn LiDAR** | `ros2_ws/src/amr_robot_agent/amr_robot_agent/docking_controller.py` & `robot_agent_node.py` | Chạy `make test` -> `make reset-sim` |
| **Sửa logic phân công nhiệm vụ / sạc / ô chờ** | `ros2_ws/src/amr_task_manager/amr_task_manager/task_engine.py`, `ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/{fleet_adapter_node.py,resource_manager.py}` | Chạy `make test` -> `make reset-sim` |
| **Thay đổi giao diện Dashboard** | `frontend/src/App.tsx` & `frontend/src/components/{LiveMapCanvas,SystemResourcesPanel,TestingToolsPanel}.tsx` | Chạy `make build-frontend` |

---

## 12. Định hướng triển khai robot thật

> **Trạng thái Phase 8–9:** **Chưa triển khai và chưa kiểm chứng trên phần cứng thật.** Toàn bộ kiến trúc Nav2-Native ở Phase 7.9 được thiết kế để giảm tối đa khoảng cách Sim2Real khi bạn chuyển sang robot thật.

### Cấu hình phần cứng mục tiêu

- **Máy tính trên robot:** **Raspberry Pi** chạy ROS 2 Jazzy + CycloneDDS (mỗi robot 1 namespace riêng `/robot_01`, `/robot_02`, `/robot_03`).
- **Vi điều khiển tầng thấp:** **ESP32-S3** kết nối **micro-ROS** (`921600 baud` qua udev symlink `/dev/amr_esp32`), điều khiển cầu H motor, đọc **Encoder** bánh xe và cảm biến **IMU MPU6050**, bắt buộc bật hardware watchdog (`<= 500 ms` không nhận `cmd_vel` -> dừng bánh).
- **Cảm biến & truyền động:** **YDLIDAR** 2D (`/dev/amr_lidar`) + **Differential Drive** với bánh xe đường kính **`87 mm`** (`wheel_radius = 0.0435 m`).

### Các thành phần tái sử dụng trực tiếp từ mô phỏng

Toàn bộ tầng **Fleet Manager (`amr_fleet_adapter`)**, **Task Engine**, **Station Resource Manager**, **Backend FastAPI**, **Web Dashboard**, **EKF + AMCL**, **Nav2 (`NavFn A* + MPPI`)**, **Straight Reverse Docking** và **Safety Velocity Guard** được tái sử dụng **giữ nguyên logic**, chỉ thay nguồn dữ liệu Gazebo bằng driver phần cứng thật qua đúng hợp đồng topic:

| ROS 2 Topic / TF | Mô phỏng (Gazebo) | Robot thật (Phase 8–9) |
| --- | --- | --- |
| `/<ns>/cmd_vel` | Gazebo `DiffDrive` | ESP32-S3 (`micro_ros_agent`) |
| `/<ns>/odom/unfiltered` & `/<ns>/joint_states` | Gazebo `DiffDrive` | ESP32-S3 wheel encoders |
| `/<ns>/imu/data` | Gazebo `imu` | ESP32-S3 MPU6050 |
| `/<ns>/scan` | Gazebo `gpu_lidar` | `ydlidar_ros2_driver` |
| `/<ns>/odom` & TF `<ns>/odom -> <ns>/base_footprint` | `robot_localization` EKF | `robot_localization` EKF (giống hệt) |
| `/<ns>/battery_state` | `amr_robot_agent` battery model | ESP32-S3 ADC voltage divider |

### Tài nguyên chuẩn bị sẵn & Quy tắc an toàn bắt buộc

- **6 template phần cứng sẵn có trong `config/hardware_templates/`:** `raspberry_pi_bringup.yaml`, `esp32s3_microros.yaml`, `ydlidar_template.yaml`, `mpu6050_template.yaml`, `diff_drive_calibration.yaml`, `network_dds_template.yaml`, cùng launch mẫu `ros2_ws/src/amr_hardware/launch/real_robot_template.launch.py` (`use_sim_time:=false`).
- **Cảnh báo an toàn:** Nút `Stop Robot` / `Stop Fleet` trên Dashboard chỉ là **Software Stop**, **tuyệt đối không thay thế nút Hardware E-Stop vật lý** ngắt nguồn động lực motor. Trước khi thả robot thật chạy trên sàn, bắt buộc đo thực tế toàn bộ thông số `SIMULATION_ASSUMPTION` (`wheel_separation`, `encoder_cpr`, `footprint`, gia tốc phanh, hệ số ADC pin) và kiểm tra không tải (nâng bánh khỏi sàn) + kiểm tra `scripts/validate_tf.py`.
