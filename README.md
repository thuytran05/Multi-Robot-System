# warehouse_amr_system — Nền tảng Multi-Robot AMR Công nghiệp

Hệ thống quản lý và tự hành đa robot (Multi-Robot AMR Platform) xây dựng theo kiến trúc công nghiệp chuẩn trên **Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic + Nav2 + `robot_localization` EKF + AMCL + Native Open-RMF + FastAPI + React/TypeScript**.

- **Phạm vi vận hành tiêu chuẩn (Phase 7.3–7.8.2):** **5 robot Differential Drive** (`wheel_diameter = 0.087 m`) chạy full-physics **Gazebo Harmonic 8.16.0** (tách riêng Physics Server `gz sim -r -s` và GUI Client `gz sim -g`, bật/tắt GUI nóng không gián đoạn nhiệm vụ) trên bản đồ kho phân loại 2 chiều **`warehouse_large` (`36 m × 24 m`)** (**22 trạm** cấu hình YAML: 6 trạm Inbound, 8 trạm Sorting, **3 trạm Sạc `CHARGER_1..3`**, **5 ô Chờ `WAIT_1..5`**, toàn bộ 8 hành lang rộng đều 2 chiều keep-right + hành lang hẹp `large_narrow_aisle` mutex + vật cản động `pedestrian_large_01`), kèm profile **1 robot (`dev_1`)**.
- **Kiến trúc Autonomous Graph-Based AMR (Phase 7.8.2):** Centralized Fleet Management (Native Open-RMF `EasyFullControl` + `rmf_traffic_schedule` + `rmf_traffic_blockade` + `rmf_mutex_group_supervisor` + `rmf_task_dispatcher` + `StationResourceManager` OBB 2D + Direct Task Continuation `SORTING -> NEXT INBOUND` + tuyến chiến lược ổn định `/fleet/corridor_constraints` + mở lại hành lang xác nhận bằng LiDAR) kết hợp Distributed Autonomous Navigation độc lập trên từng robot (per-robot EKF + AMCL + **C++ `amr_navigation::CorridorGraphPlanner`** có route versioning/cooldown/hysteresis + **MPPI `DiffDrive` controller** chủ động né vật cản cục bộ + **Straight-Axis `PrecisionDockingController`** lùi thẳng `±4.5°` trên 22 trạm + Safety Agent 360°).
- **Dashboard Industrial Light Theme 60 FPS & Bộ công cụ Manual Testing:** Live Map Dual-Layer Canvas 2D nền sáng chuẩn công nghiệp (`#F1F5F9` / `#FFFFFF`), chuẩn hóa màu 4 loại trạm (`INBOUND` xanh dương, `SORTING` xanh lá, `CHARGER` cam vàng + `⚡` cố định mọi trạng thái, `WAIT` xám), đúng 2 toggle tuyến độc lập (**`Nav2 Path` BẬT mặc định**, **`RMF Planned` TẮT mặc định** cho debug, không có Actual Trail), lớp debug **Corridors** (tắt mặc định, có mũi tên hướng đỗ trạm), bảng **Testing Tools** gập gọn mặc định (`+1/+3/+5/+10` đơn, seed, Export JSON, Reset Session), biểu đồ **System Resources 1 Hz** (`5m/15m/30m`), hỗ trợ **NVIDIA GPU Headless EGL** và **Gazebo 3D GUI**.
- **Cô lập tuyệt đối trên máy phát triển:** Docker Compose project `warehouse_amr_system`, bridge network riêng `warehouse_amr_net`, `ROS_DOMAIN_ID=77`, cổng nội bộ `18080` / `15173`.

## Bắt đầu nhanh (Quick Start)

```bash
# Kiểm tra môi trường & GPU NVIDIA
make check-env && make check-gpu

# Vận hành & Kiểm thử nhanh (Phase 7.8.2 — không ép rebuild ROS):
make run              # Chạy 5 robot GPU Headless (MPPI + CorridorGraphPlanner + Straight Docking, 3C/5W)
make gui              # Mở cửa sổ Gazebo GUI quen thuộc gắn vào mô phỏng đang chạy
make gui-stop         # Đóng CHỈ Gazebo GUI (vật lý, đơn hàng & Dashboard tiếp tục chạy)
make status           # Xem trạng thái 5 robot, docking, đơn hàng, an toàn & CPU/RTF
make test-3           # Bơm & theo dõi 3 đơn hàng (hoặc make test-5 / make test-10, thêm FRESH=1 để reset sạch)
make test-summary     # Xem tổng hợp các phiên test thủ công gần đây
make reset-sim        # Reset sạch mô phỏng 5 robot
make stop             # Dừng CHỈ tiến trình mô phỏng (giữ container & Dashboard)

# Các lệnh khởi chạy đầy đủ (kèm rebuild ROS / chọn 1 robot debug / CPU fallback):
make demo-5-gpu       # 5 robot Gazebo Server (NVIDIA GPU EGL)
make demo-5-gui       # Khởi động ngay 5 robot + Gazebo GUI (NVIDIA GPU)
make demo-5           # 5 robot Gazebo Headless (CPU fallback)
make demo-1-gpu       # 1 robot debug (hoặc make demo-1-gui / make demo-1)
```

Mở trung tâm điều hành tại `http://127.0.0.1:15173`. Xem hướng dẫn nhanh tại [docs/QUICK_START.md](./docs/QUICK_START.md) và hướng dẫn kiểm thử thủ công tại [docs/MANUAL_TEST_GUIDE.md](./docs/MANUAL_TEST_GUIDE.md).

## Tài liệu Dự án (Tiếng Việt)

- **Hướng dẫn Kiểm thử Thủ công (Phase 7.8.1):** [docs/MANUAL_TEST_GUIDE.md](./docs/MANUAL_TEST_GUIDE.md)
- **Khởi chạy nhanh (cho máy đã cài Docker):** [docs/QUICK_START.md](./docs/QUICK_START.md)
- **Cài đặt từng bước (30 mục copy-paste):** [docs/INSTALLATION.md](./docs/INSTALLATION.md)
- **Báo cáo Nghiệm thu Phase 7.8.2 (Straight Docking, Bidirectional Graph, Direct Continuation & MPPI):** [docs/PHASE_7_8_2_REPORT.md](./docs/PHASE_7_8_2_REPORT.md)
- **Báo cáo Nghiệm thu Phase 7.8.1 (Autonomous Graph Planner, Precision Docking & Manual Testing):** [docs/PHASE_7_8_1_REPORT.md](./docs/PHASE_7_8_1_REPORT.md)
- **Báo cáo Nghiệm thu Phase 7.8 (Hybrid Corridor-Based Navigation & DWB/RPP/MPPI):** [docs/PHASE_7_8_REPORT.md](./docs/PHASE_7_8_REPORT.md)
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
- `scripts/` & `tests/`: Công cụ sinh tài sản kho, kiểm tra TF, mở/đóng Gazebo GUI nóng (`gazebo_gui.sh`), bộ công cụ kiểm thử thủ công (`manual_test.py`), kịch bản & UAT Phase 7.7–7.8.2, và unit tests tự động (`make test`: **48/48 PASS**).
- `.agents/`: 16 Rules, 20 Domain Skills, 20 Workflow Skills, 12 Persistent Context docs và 4 Templates cho Antigravity.
