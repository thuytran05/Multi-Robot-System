# warehouse_amr_system — Nền tảng Multi-Robot AMR Công nghiệp

Hệ thống quản lý và tự hành đa robot (Multi-Robot AMR Platform) hướng tới kiến trúc công nghiệp thực tế, xây dựng trên **Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic + Nav2 + robot_localization EKF + Open-RMF + FastAPI + React/TypeScript**.

- **Kịch bản ứng dụng đầu tiên:** Kho phân loại tự động (`20 m × 15 m`) với mặc định **5 robot Differential Drive** (`wheel_diameter = 0.087 m`), hỗ trợ mở rộng linh hoạt qua cấu hình YAML (`1 / 5 / 10 / 20` robot).
- **Kiến trúc:** Centralized Fleet Management (Open-RMF + Traffic Coordinator + WMS Task Engine + Backend/Dashboard) kết hợp Distributed Autonomous Navigation (per-robot EKF + AMCL + Nav2 + Safety Agent).
- **Cô lập tuyệt đối trên máy phát triển:** Docker Compose project `warehouse_amr_system`, bridge network riêng `warehouse_amr_net`, `ROS_DOMAIN_ID=77`, cổng nội bộ `18080` / `15173`.

## Bắt đầu nhanh (Quick Start)

```bash
make build
make demo-5
```

Mở trung tâm điều hành tại `http://127.0.0.1:15173`.

## Tài liệu Dự án (Tiếng Việt)

- **Cài đặt từng bước (30 mục copy-paste):** [docs/INSTALLATION.md](./docs/INSTALLATION.md)
- **Khởi chạy nhanh:** [docs/QUICK_START.md](./docs/QUICK_START.md)
- **Hướng dẫn sử dụng 9 trang Dashboard:** [docs/USER_GUIDE.md](./docs/USER_GUIDE.md)
- **Kiến trúc hệ thống:** [docs/ARCHITECTURE.md](./docs/ARCHITECTURE.md)
- **Báo cáo kiểm thử & Benchmark thực tế:** [docs/TEST_REPORT.md](./docs/TEST_REPORT.md)
- **Kiểm toán Hệ thống Độc lập & Gia cố (Phase 7.1):** [docs/SYSTEM_AUDIT.md](./docs/SYSTEM_AUDIT.md)
- **Kiểm toán Tích hợp Open-RMF:** [docs/OPEN_RMF_INTEGRATION_AUDIT.md](./docs/OPEN_RMF_INTEGRATION_AUDIT.md)
- **Phương pháp Benchmark Công bằng:** [docs/BENCHMARK_METHODOLOGY.md](./docs/BENCHMARK_METHODOLOGY.md)
- **Báo cáo Mở rộng Quy mô (`warehouse_large` 36×24m):** [docs/SCALABILITY_REPORT.md](./docs/SCALABILITY_REPORT.md)
- **Báo cáo Soak Test Dài hạn (30 phút Gazebo):** [docs/LONG_DURATION_TEST_REPORT.md](./docs/LONG_DURATION_TEST_REPORT.md)
- **Giới hạn Hệ thống đã Biết:** [docs/KNOWN_LIMITATIONS.md](./docs/KNOWN_LIMITATIONS.md)
- **Xử lý sự cố:** [docs/TROUBLESHOOTING.md](./docs/TROUBLESHOOTING.md)
- **Kế hoạch & Template chuyển sang 3 robot thật (Sim2Real):** [docs/HARDWARE_MIGRATION.md](./docs/HARDWARE_MIGRATION.md)
- **Tài liệu bàn giao kỹ thuật:** [docs/HANDOVER.md](./docs/HANDOVER.md)

## Cấu trúc Thư mục Chính

- `ros2_ws/src/`: 10 ROS 2 Jazzy package (`amr_interfaces`, `amr_description`, `amr_simulation`, `amr_localization`, `amr_navigation`, `amr_robot_agent`, `amr_fleet_adapter`, `amr_task_manager`, `amr_bringup`, `amr_hardware`).
- `config/`: Nguồn chân lý tọa độ kho (`warehouse/`), profile đội xe (`fleet/`), cấu hình Open-RMF & CycloneDDS (`rmf/`), template Sim2Real (`hardware_templates/`).
- `backend/`: FastAPI + WebSocket server kết nối ROS 2 DDS với giao diện lưu trữ mở rộng.
- `frontend/`: Commercial AMR Control Center (React + TypeScript + Tailwind + Live Map Canvas).
- `docker/` & `.devcontainer/`: Cấu hình Docker Compose & Dev Container cô lập.
- `scripts/` & `tests/`: Công cụ sinh tài sản kho, kiểm tra TF, benchmark tái lập và kiểm thử tự động.
- `.agents/`: Bộ 16 Rules, 20 Domain Skills, 20 Workflow Skills, 12 Persistent Context docs và 4 Templates cho Antigravity.
