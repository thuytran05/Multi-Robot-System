# warehouse_amr_system — Nền tảng Multi-Robot AMR Công nghiệp

Hệ thống quản lý và tự hành đa robot (Multi-Robot AMR Platform) xây dựng theo kiến trúc công nghiệp chuẩn trên **Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic + Nav2 + `robot_localization` EKF + AMCL + Native Open-RMF + FastAPI + React/TypeScript**.

- **Phạm vi vận hành tiêu chuẩn (Phase 7.3–7.7):** **5 robot Differential Drive** (`wheel_diameter = 0.087 m`) chạy full-physics **Gazebo Harmonic 8.16.0** (tách riêng Physics Server `gz sim -r -s` và GUI Client `gz sim -g`, bật/tắt GUI nóng không gián đoạn nhiệm vụ) trên bản đồ kho phân loại rộng **`warehouse_large` (`36 m × 24 m`)** (6 trạm Inbound, 8 trạm Sorting, 8 trạm Sạc, 12 ô Chờ, vật cản động vật lý `pedestrian_large_01`), kèm profile **1 robot (`dev_1`)** phục vụ debug và phát triển. Kiến trúc hoàn toàn cấu hình qua YAML, không hardcode số lượng robot.
- **Kiến trúc AMR Thực thụ (Phase 7.7):** Centralized Fleet Management (Native Open-RMF `EasyFullControl` + `rmf_traffic_schedule` + `rmf_traffic_blockade` + `rmf_mutex_group_supervisor` cho 22 trạm & 9 đoạn hành lang hai chiều + `rmf_task_dispatcher` + `StationResourceManager` OBB 2D cho đủ 4 loại trạm + phân công thông minh đa yếu tố `TaskEngine` + đổi tuyến toàn cục phối hợp Open-RMF khi LiDAR/Nav2 phát hiện tắc hành lang) kết hợp Distributed Autonomous Navigation (per-robot EKF + AMCL + Nav2 + Safety Agent 360°).
- **Dashboard Industrial Light Theme 60 FPS & System Resources 1 Hz:** Live Map Dual-Layer Canvas 2D nền sáng chuẩn công nghiệp (`#F1F5F9` / `#FFFFFF`), chuẩn hóa màu 4 loại trạm (`INBOUND` xanh dương, `SORTING` xanh lá, `CHARGER` cam vàng + `⚡` cố định mọi trạng thái, `WAIT` xám), **RMF Planned Route nguyên tử không vòng lặp** (phân biệt rõ nét đứt **RMF Confirmed** với nét chấm **Graph Preview**) và **Nav2 Path** nét liền độc lập (rút ngắn liên tục theo polyline), bảng chỉ số vận hành AMR (Throughput, Loaded/Empty Deadhead, Utilization, Replans, Blocker/Negotiation), biểu đồ **System Resources 1 Hz** tách biệt Host vs Docker Project CPU/RAM/GPU/RTF (`5m/15m/30m`), hỗ trợ **NVIDIA GPU Headless EGL** và **Gazebo 3D GUI**.
- **Cô lập tuyệt đối trên máy phát triển:** Docker Compose project `warehouse_amr_system`, bridge network riêng `warehouse_amr_net`, `ROS_DOMAIN_ID=77`, cổng nội bộ `18080` / `15173`.

## Bắt đầu nhanh (Quick Start)

```bash
# Kiểm tra môi trường & GPU NVIDIA
make check-env && make check-gpu

# Chạy 5 robot trên kho rộng 36m x 24m (tách Server/GUI giống Linorobot2):
make demo-5-gpu       # 5 robot Gazebo Server (NVIDIA GPU EGL — khuyến nghị, sẵn sàng gắn GUI)
make gazebo-gui       # Mở cửa sổ Gazebo GUI quen thuộc gắn vào mô phỏng đang chạy (Balanced)
make gazebo-gui-stop  # Đóng CHỈ Gazebo GUI (vật lý, đơn hàng & Dashboard tiếp tục chạy)
make demo-5-gui       # Khởi động ngay 5 robot + Gazebo GUI quen thuộc (NVIDIA GPU)
make demo-5           # 5 robot Gazebo Headless (CPU fallback)

# Chế độ 1 robot debug:
make demo-1-gpu   # hoặc make demo-1-gui / make demo-1

# Chạy 6 kịch bản chứng minh năng lực AMR & benchmark AMR vs AGV (Phase 7.7):
make scenario-1   # .. make scenario-6 hoặc make scenarios-all
make bench-amr-vs-agv
```

Mở trung tâm điều hành tại `http://127.0.0.1:15173`. Chi tiết xem tại [docs/QUICK_START.md](./docs/QUICK_START.md).

## Tài liệu Dự án (Tiếng Việt)

- **Khởi chạy nhanh (cho máy đã cài Docker):** [docs/QUICK_START.md](./docs/QUICK_START.md)
- **Cài đặt từng bước (30 mục copy-paste):** [docs/INSTALLATION.md](./docs/INSTALLATION.md)
- **Báo cáo Nghiệm thu Phase 7.7 (AMR Autonomy, Traffic Coordination & Route Integrity):** [docs/PHASE_7_7_REPORT.md](./docs/PHASE_7_7_REPORT.md)
- **Báo cáo Nghiệm thu Phase 7.6 & Hướng dẫn Gazebo Server/GUI:** [docs/PHASE_7_6_REPORT.md](./docs/PHASE_7_6_REPORT.md) · [docs/GAZEBO_GUI_GUIDE.md](./docs/GAZEBO_GUI_GUIDE.md)
- **Báo cáo Nghiệm thu Phase 7.5 & Profiling Hiệu năng Runtime:** [docs/PHASE_7_5_REPORT.md](./docs/PHASE_7_5_REPORT.md) · [docs/RUNTIME_PERFORMANCE_PROFILING.md](./docs/RUNTIME_PERFORMANCE_PROFILING.md)
- **Báo cáo Nghiệm thu Phase 7.4 & Quản lý Tài nguyên Trạm Sạc/Ô Chờ:** [docs/PHASE_7_4_REPORT.md](./docs/PHASE_7_4_REPORT.md) · [docs/CHARGING_RESOURCE_MANAGEMENT.md](./docs/CHARGING_RESOURCE_MANAGEMENT.md)
- **Báo cáo Nghiệm thu Phase 7.3 & CPU Profiling:** [docs/PHASE_7_3_REPORT.md](./docs/PHASE_7_3_REPORT.md)
- **Báo cáo Phase 7.2 & Nghiệm thu UAT:** [docs/PHASE_7_2_REPORT.md](./docs/PHASE_7_2_REPORT.md) · [docs/USER_ACCEPTANCE_TEST.md](./docs/USER_ACCEPTANCE_TEST.md)
- **Kiến trúc Dashboard 60 FPS & Polyline Projection:** [docs/DASHBOARD_RENDERING_ARCHITECTURE.md](./docs/DASHBOARD_RENDERING_ARCHITECTURE.md)
- **Tăng tốc GPU NVIDIA & Khắc phục Gazebo GUI:** [docs/GPU_ACCELERATION.md](./docs/GPU_ACCELERATION.md) · [docs/GAZEBO_GUI_TROUBLESHOOTING.md](./docs/GAZEBO_GUI_TROUBLESHOOTING.md)
- **Hướng dẫn sử dụng 9 trang Dashboard:** [docs/USER_GUIDE.md](./docs/USER_GUIDE.md)
- **Kiến trúc hệ thống & Kiểm toán Open-RMF:** [docs/ARCHITECTURE.md](./docs/ARCHITECTURE.md) · [docs/OPEN_RMF_INTEGRATION_AUDIT.md](./docs/OPEN_RMF_INTEGRATION_AUDIT.md)
- **Báo cáo kiểm thử & Benchmark:** [docs/TEST_REPORT.md](./docs/TEST_REPORT.md) · [docs/BENCHMARK_METHODOLOGY.md](./docs/BENCHMARK_METHODOLOGY.md)
- **Giới hạn hệ thống & Xử lý sự cố:** [docs/KNOWN_LIMITATIONS.md](./docs/KNOWN_LIMITATIONS.md) · [docs/TROUBLESHOOTING.md](./docs/TROUBLESHOOTING.md)
- **Kế hoạch Sim2Real (Phase 8–9) & Bàn giao:** [docs/HARDWARE_MIGRATION.md](./docs/HARDWARE_MIGRATION.md) · [docs/HANDOVER.md](./docs/HANDOVER.md)

## Cấu trúc Thư mục Chính

- `ros2_ws/src/`: 10 ROS 2 Jazzy packages (`amr_interfaces`, `amr_description`, `amr_simulation`, `amr_localization`, `amr_navigation`, `amr_robot_agent`, `amr_fleet_adapter`, `amr_task_manager`, `amr_bringup`, `amr_hardware`).
- `config/`: Nguồn chân lý tọa độ kho (`warehouse/`), profile đội xe (`fleet/`), cấu hình Open-RMF & CycloneDDS (`rmf/`), template Sim2Real (`hardware_templates/`).
- `backend/`: FastAPI + WebSocket 10 Hz server kết nối ROS 2 DDS.
- `frontend/`: Commercial AMR Control Center (React + TypeScript + Tailwind + 60 FPS Live Map Canvas).
- `docker/` & `.devcontainer/`: Cấu hình Docker Compose cô lập (CPU / GPU Headless EGL / GPU GUI).
- `scripts/` & `tests/`: Công cụ sinh tài sản kho, kiểm tra TF, mở/đóng Gazebo GUI nóng (`gazebo_gui.sh`), 6 kịch bản AMR (`run_phase77_scenarios.py`), benchmark AMR vs AGV (`run_phase77_amr_vs_agv_bench.py`), UAT 10 đơn và unit tests (`make test`: 38/38 PASS).
- `.agents/`: 16 Rules, 20 Domain Skills, 20 Workflow Skills, 12 Persistent Context docs và 4 Templates cho Antigravity.
