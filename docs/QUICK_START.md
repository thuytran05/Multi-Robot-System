# Quick Start — `warehouse_amr_system`

Khởi chạy nhanh hệ thống 5 robot AMR trong kho phân loại tự động (`20 m × 15 m`) chỉ với 3 bước:

```bash
# 1. Clone và khởi tạo cấu hình cô lập (ROS_DOMAIN_ID=77, ports 18080/15173)
git clone https://github.com/thuytran05/Multi-Robot-System.git
cd Multi-Robot-System
make init

# 2. Build Docker images (ROS 2 Jazzy + Gazebo Harmonic + Open-RMF + Web Dashboard)
make build

# 3. Khởi chạy demo 5 robot Gazebo + Open-RMF + Dashboard
make demo-5
```

Sau ~30 giây khởi tạo:
- **Mở Web Dashboard:** `http://127.0.0.1:15173`
- **Kiểm tra TF 5 robot:** `make validate-tf FLEET_PROFILE=standard_5`
- **Chạy test tự động:** `make test`
- **Dừng hệ thống (chỉ riêng dự án này):** `make stop-sim && make down`

Xem hướng dẫn chi tiết 30 mục tại [docs/INSTALLATION.md](./docs/INSTALLATION.md).
