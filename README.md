# warehouse_amr_system — Nền tảng Multi-Robot AMR Công nghiệp

Hệ thống quản lý và tự hành đa robot (Multi-Robot AMR Platform) xây dựng trên **Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic + Native Nav2 (`NavFn A* + MPPI`) + `robot_localization` EKF + AMCL + FastAPI + React/TypeScript** (hỗ trợ chế độ Open-RMF legacy tùy chọn khi mở rộng quy mô lớn).

- **Phạm vi vận hành tiêu chuẩn (Phase 7.9 — Pure Nav2-Native):** **5 robot Differential Drive** (`wheel_diameter = 0.087 m`, định hướng Raspberry Pi / ESP32 / MPU6050) chạy full-physics **Gazebo Harmonic 8.16.0** (tách riêng Physics Server `gz sim -r -s` và GUI Client `gz sim -g`, bật/tắt GUI nóng không gián đoạn nhiệm vụ) trên bản đồ kho **`warehouse_large` (`36 m × 24 m`)** với **22 trạm bố trí cân đối** (`6` Inbound, `8` Sorting, **`3` Chargers hàng Bắc `x=8, 18, 28`** cách đều `10 m`, **`5` Waiting Bays hàng Nam `x=6, 12, 18, 24, 30`** cách đều `6 m`, 5 robot spawn đúng tâm), kèm profile **1 robot (`dev_1`)**.
- **Kiến trúc Nav2-Native Đơn giản & Tự chủ (Phase 7.9):** Mỗi robot chạy độc lập toàn bộ ROS 2 Navigation Stack (**AMCL + EKF + `nav2_navfn_planner::NavfnPlanner` A\* + `nav2_mppi_controller::MPPIController` DiffDrive + Straight Reverse Docking `±4.5°` + Safety Velocity Guard 360°**), **không phụ thuộc Open-RMF và CorridorGraphPlanner** ở chế độ mặc định. Fleet server chỉ quản lý hàng đợi đơn hàng (`TaskEngine`), phân công trực tiếp & Direct Task Continuation (`SORTING -> NEXT INBOUND`), quản lý tài nguyên trạm sạc/ô chờ OBB 2D (`StationResourceManager`), và phục hồi tối thiểu khi 2 robot kẹt đối đầu.
- **Dashboard Industrial Light Theme 60 FPS & Auto-Stop Test Hygiene:** Live Map nền sáng (`#F1F5F9` / `#FFFFFF`), chỉ hiển thị **1 Global Path chính** từ Nav2 (mặc định ON) + Target + tùy chọn **Local Trajectory** MPPI (mặc định OFF, không có RMF Planned / Corridors / Actual Trail), chuẩn hóa màu 4 loại trạm, bảng **Testing Tools** gập gọn mặc định, biểu đồ **System Resources 1 Hz**, và tự động dừng mô phỏng (`make stop-sim`) sau mọi script kiểm thử tự động.
- **Cô lập tuyệt đối trên máy phát triển:** Docker Compose project `warehouse_amr_system`, bridge network riêng `warehouse_amr_net`, `ROS_DOMAIN_ID=77`, cổng nội bộ `18080` / `15173`.

## Bắt đầu nhanh (Quick Start)

```bash
# Kiểm tra môi trường & GPU NVIDIA
make check-env && make check-gpu

# Vận hành & Kiểm thử nhanh (Phase 7.9 Nav2-Native — không ép rebuild ROS):
make run              # Chạy 5 robot GPU Headless (NavFn A* + MPPI + Straight Docking, ZERO RMF, 3C/5W cân đối)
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
- **Báo cáo Nghiệm thu Phase 7.9 (Simplified Nav2-Native: NavFn A\* + MPPI, 3C/5W Cân đối & Auto-Stop):** [docs/PHASE_7_9_REPORT.md](./docs/PHASE_7_9_REPORT.md)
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
- `scripts/` & `tests/`: Công cụ sinh tài sản kho, kiểm tra TF, mở/đóng Gazebo GUI nóng (`gazebo_gui.sh`), bộ công cụ kiểm thử thủ công (`manual_test.py`), bộ kiểm thử tự động có auto-stop (`run_phase79_validation.py`), và unit tests tự động (`make test`: **49/49 PASS**).
- `.agents/`: 16 Rules, 20 Domain Skills, 20 Workflow Skills, 12 Persistent Context docs và 4 Templates cho Antigravity.
