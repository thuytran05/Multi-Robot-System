# Hướng dẫn Khởi chạy Nhanh (`QUICK_START.md`)

Tài liệu dành cho kỹ sư/người dùng **đã cài sẵn Docker + Docker Compose** (và NVIDIA Container Toolkit nếu chạy GPU). Toàn bộ lệnh bên dưới sử dụng bản đồ kho hàng mặc định **`warehouse_large` (`36 m × 24 m`)** với quy mô tiêu chuẩn **5 robot Gazebo full-physics + Nav2 + AMCL + EKF + Native Open-RMF** (cùng chế độ **1 robot debug**), tuyệt đối cô lập khỏi các dự án Docker khác.

---

## 1. Cập nhật mã nguồn mới nhất từ GitHub

```bash
cd Multi-Robot-System
make stop-sim
git pull --ff-only origin main
```

---

## 2. Kiểm tra môi trường & GPU (chỉ đọc)

```bash
make check-env
make check-gpu
```

---

## 3. Build hệ thống (Docker images + ROS 2 + Frontend)

```bash
# Tạo file .env từ mẫu (chỉ chạy lần đầu nếu chưa có)
make init

# Build Docker images (ROS 2 Jazzy + Frontend)
make build

# Nếu chỉ sửa mã nguồn giao diện Frontend, rebuild nhanh container Frontend:
make build-frontend
```

---

## 4. Chạy nhanh & Kiểm thử Thủ công (Phase 7.8.1 — Khuyến nghị)

Hệ thống tách riêng **Gazebo Physics Server (`gz sim -r -s`)** và **Gazebo GUI Client (`gz sim -g`)**, mặc định sử dụng **`CorridorGraphPlanner` + `DWB` + `PrecisionDockingController`**, và không ép rebuild ROS mỗi lần chạy:

```bash
# Khởi chạy nhanh 5 robot GPU Server (không ép colcon build)
make run

# Xem nhanh trạng thái 5 robot, docking, đơn hàng & an toàn
make status

# Mở / đóng Gazebo GUI quen thuộc bất kỳ lúc nào mà không mất đơn!
make gui                           # Mở Gazebo GUI (profile Balanced; hoặc GUI_QUALITY=high)
make gui-stop                      # Đóng CHỈ GUI — robot, đơn hàng & Dashboard chạy tiếp!

# Chạy kiểm thử nhanh 3 / 5 / 10 đơn (mặc định inject; thêm FRESH=1 để reset sạch)
make test-3
make test-5 TASK_SEED=781
make test-10 FRESH=1
make test-summary                  # Xem tổng hợp các lần chạy thủ công gần đây

# Reset sạch hoặc dừng chỉ mô phỏng (giữ container & Dashboard)
make reset-sim
make stop

# Hoặc khởi động kèm rebuild ROS + GUI ngay từ đầu:
make demo-5-gpu
make demo-5-gui

# Tùy chọn tắt người đi bộ động (mặc định bật):
make demo-5-gpu ENABLE_PEDESTRIAN=false
```

*(Chi tiết toàn bộ quy trình test thủ công xem [docs/MANUAL_TEST_GUIDE.md](./MANUAL_TEST_GUIDE.md). Nếu gặp lỗi xác thực X11 trên máy host, chạy `xhost +local:docker` rồi chạy lại `make gui`.)*

---

## 5. Chạy 5 robot GPU Headless (Khuyến nghị vận hành dài hạn / benchmark)

Không mở cửa sổ Gazebo GUI để tiết kiệm tài nguyên, vẫn tận dụng **NVIDIA GPU (EGL)** cho toàn bộ cảm biến `gpu_lidar`:

```bash
make demo-5-gpu
```

---

## 6. Chạy 1 robot Debug hoặc 5 robot Fallback thuần CPU

```bash
# 1 robot debug trên bản đồ kho 36m x 24m (GPU headless hoặc GUI)
make demo-1-gpu
make demo-1-gui

# 5 robot fallback thuần CPU (dành cho máy không có GPU NVIDIA)
make demo-5

# Chạy 6 kịch bản chứng minh năng lực AMR & benchmark AMR vs AGV (Phase 7.7)
make scenario-1       # Intersection Conflict
make scenario-2       # Unexpected Obstacle (LiDAR + Nav2)
make scenario-3       # Blocked Aisle (Sensor-driven Open-RMF Global Reroute)
make scenario-4       # Intelligent Task Allocation
make scenario-5       # Charging Contention & Footprint Vacate
make scenario-6       # Robot Failure Recovery
make scenarios-all    # Chạy cả 6 kịch bản
make bench-amr-vs-agv # So sánh công bằng AMR Intelligent vs AGV Baseline

# Chạy các kịch bản & benchmark Phase 7.8 / 7.8.1 (CorridorGraphPlanner + DWB + Precision Docking)
make run                                                                            # Mặc định 7.8.1: corridor_graph + dwb
make demo-5-gpu PLANNER_TYPE=navfn CONTROLLER_TYPE=dwb                              # Đối chứng NavfnPlanner
make demo-5-gpu CONTROLLER_TYPE=rpp NAVIGATION_MODE=waypoint_legacy                 # Chế độ đối chứng 7.7
make bench-controllers # So sánh RPP vs DWB vs MPPI trên Gazebo 5 robot
make scenarios-78      # 7 kịch bản Phase 7.8 S1–S7
make bench-78-vs-77    # Benchmark công bằng Phase 7.7 vs Phase 7.8 (cùng 6/6 đơn)
make uat-78-10task     # Nghiệm thu E2E Phase 7.8
python3 scripts/run_phase781_scenarios.py                  # Kịch bản Phase 7.8.1 (S1, S2, S3/S6, D8)
python3 scripts/run_phase781_targeted_s4_s5_s7_dock.py     # Kịch bản S4, S5, S7, D3 (Phase 7.8.1)
python3 scripts/run_phase781_final_10task_uat.py           # Nghiệm thu E2E 10 đơn Phase 7.8.1
```

> **Lưu ý chuyển chế độ an toàn:** Mọi lệnh `make demo-*`, `make up*` đều tự động gọi `make stop-sim` trước khi chuyển chế độ CPU / GPU / GUI, đảm bảo không để lại tiến trình ROS 2/Gazebo cũ và không gây xung đột container.

---

## 7. Mở Web Dashboard 60 FPS

Mở trình duyệt tại:

- **AMR Fleet Dashboard:** `http://127.0.0.1:15173`
- **Backend REST API / Swagger:** `http://127.0.0.1:18080/docs`

Trên trang **Live Map** & **Charging Management**:
- Mặc định bật **RMF Planned (nét đứt)**, tắt **Nav2 Path (nét liền)** — có thể bật/tắt độc lập.
- Click chọn từng robot (hoặc chip dưới Legend) để highlight tuyến và làm mờ các robot khác; di chuột vào từng trạm sạc để xem trạng thái 6 mức (`AVAILABLE / RESERVED / CHARGING / OCCUPIED / VACATING / BLOCKED`) và robot đang giữ chỗ/chiếm dụng vật lý.
- Trên trang **Charging Management**, bấm **Charge** sẽ tự động chọn trạm sạc trống thực tế theo chi phí đồ thị (hoặc xếp hàng `WAITING_FOR_CHARGER` nếu tất cả trạm bận); robot sạc đầy tự động rời trạm về ô `WAIT_*` trống và chỉ giải phóng trạm sau khi toàn bộ footprint thoát vùng docking.
- Cuộn chuột trực tiếp trên vùng bản đồ để Zoom mượt theo vị trí con trỏ (không kéo cuộn trang web), kéo chuột để Pan, nhấn **Fit** để căn toàn bộ kho `36 m × 24 m`.

---

## 8. Tạo nhiệm vụ thủ công & Bật Auto WMS

### Tạo task thủ công qua REST API (hoặc trang Task Management trên Dashboard)
```bash
curl -X POST http://127.0.0.1:15173/api/tasks \
  -H "Content-Type: application/json" \
  -d '{"pickup_station":"INBOUND_1","dropoff_station":"SORTING_A","priority":3,"parcel_id":"PKG-QUICK-01"}'
```

### Bật / Tắt Auto WMS (sinh đơn tự động theo seed cố định)
```bash
# Bật Auto WMS (1 đơn mỗi 40s — phù hợp thông lượng 5 robot trên kho 36m x 24m)
curl -X POST http://127.0.0.1:15173/api/tasks/auto \
  -H "Content-Type: application/json" \
  -d '{"enabled":true,"interval_sec":40.0,"seed":42}'

# Tắt Auto WMS
curl -X POST http://127.0.0.1:15173/api/tasks/auto \
  -H "Content-Type: application/json" \
  -d '{"enabled":false,"interval_sec":40.0,"seed":42}'
```

---

## 9. Xem Log, Kiểm tra TF & Chạy Test tự động

```bash
# Xem log ROS 2 / Gazebo / Nav2 / Open-RMF
tail -f benchmarks/logs/sim_launch.log

# Xem log tổng hợp các container thuộc dự án
make logs

# Kiểm tra cây TF đơn sở hữu cho toàn đội 5 robot
make validate-tf FLEET_PROFILE=standard_5

# Giám sát GPU & VRAM thực tế
watch -n 1 nvidia-smi

# Chạy toàn bộ test tự động (Python pytest + Frontend polyline projection tests)
make test
```

---

## 10. Dừng hệ thống (An toàn — không ảnh hưởng project Docker khác)

```bash
# Chỉ dừng mô phỏng ROS 2 (giữ container & Dashboard đang chạy)
make stop-sim

# Dừng toàn bộ 3 container của riêng warehouse_amr_system
make down
```
