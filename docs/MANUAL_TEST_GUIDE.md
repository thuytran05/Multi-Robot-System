# Hướng dẫn Kiểm thử Thủ công — `warehouse_amr_system` (Phase 7.8.1)

Tài liệu cung cấp quy trình **copy-paste trực tiếp** để vận hành, quan sát trên Dashboard/Gazebo GUI và tự kiểm thử đội xe **5 robot Gazebo full-physics + `CorridorGraphPlanner` + Precision Docking + Native Open-RMF** trên bản đồ **`warehouse_large` (`36 m × 24 m`)**.

> **An toàn cô lập:** Toàn bộ lệnh chỉ thao tác trên project Docker `warehouse_amr_system` (`ROS_DOMAIN_ID=77`, `GZ_PARTITION=warehouse_amr_77`, cổng `18080`/`15173`), **tuyệt đối không đụng chạm** tới `airport_guide_*` hay các dự án Docker khác.

---

## 1. Cập nhật mã nguồn & Build (chỉ chạy khi cần)

```bash
cd Multi-Robot-System
make stop
git pull --ff-only origin main
```

- **Chỉ rebuild ROS 2 khi có thay đổi C++/Python trong `ros2_ws/`:**
  ```bash
  make build-ros
  ```
- **Chỉ rebuild Frontend khi có thay đổi trong `frontend/`:**
  ```bash
  make build-frontend
  ```
- **Build lại toàn bộ Docker image (lần cài đầu hoặc khi sửa `docker/`):**
  ```bash
  make build
  ```

*(Từ Phase 7.8.1, lệnh `make run` **không ép `colcon build`** mỗi lần chạy nên khởi động rất nhanh.)*

---

## 2. Khởi chạy hệ thống 5 robot & Mở Dashboard

```bash
# Khởi chạy 5 robot Gazebo GPU Headless (dwb + CorridorGraphPlanner + Precision Docking)
make run
```

Đợi ~15–25 giây để 5 robot khởi tạo hoàn tất, sau đó kiểm tra nhanh trạng thái đội xe:

```bash
make status
```

Mở trình duyệt Web Dashboard tại:
- **AMR Fleet Control Center:** `http://127.0.0.1:15173`
- **Backend REST API / Swagger:** `http://127.0.0.1:18080/docs`

### Gợi ý quan sát nhanh trên Live Map
1. Mặc định **RMF Planned** (nét đứt) đang **BẬT** và **Nav2 Path** (nét liền) đang **TẮT**.
2. Bật thêm **Nav2 Path** để quan sát trực tiếp Global Path do từng robot tự lập bằng `CorridorGraphPlanner` bám đúng trục hành lang, bo góc mượt, không cắt chéo kệ hàng.
3. Bật tùy chọn **Corridors** (mặc định tắt) nếu muốn xem vùng hành lang 2 chiều/1 chiều và **mũi tên hướng đỗ mục tiêu** tại 34 trạm.
4. Click chọn một robot bất kỳ để xem ở cột Inspector:
   - `Global Planner: CorridorGraphPlanner`
   - `Docking State`: `NAVIGATING_TO_STATION -> PRE_DOCKING -> ALIGNING -> DOCKING -> DOCKED -> UNDOCKING` kèm sai số thực đo `(Δp, Δψ)`.
5. Cuộn chuột trực tiếp trên bản đồ để Zoom theo vị trí con trỏ (không làm cuộn trang web).

---

## 3. Mở / Tắt Gazebo 3D GUI nóng (không làm gián đoạn nhiệm vụ)

Khi mô phỏng đang chạy bằng `make run`, bạn có thể gắn cửa sổ Gazebo 3D bất cứ lúc nào để quan sát robot lùi vào trạm, tránh vật cản hoặc né nhau trên hành lang rộng:

```bash
# Gắn Gazebo GUI quen thuộc (Entity Tree + Component Inspector + World Control)
make gui

# Hoặc dùng profile chất lượng cao hơn
make gui GUI_QUALITY=high

# Đóng CHỈ cửa sổ Gazebo GUI — mô phỏng vật lý, đơn hàng và Dashboard vẫn tiếp tục chạy!
make gui-stop
```

*(Nếu hệ thống báo lỗi quyền X11 trên máy host, chạy một lần `xhost +local:docker` rồi chạy lại `make gui`.)*

---

## 4. Chạy các bài kiểm thử đơn hàng ngắn bằng CLI (`make test-3 / 5 / 10`)

Bộ công cụ `scripts/manual_test.py` có khóa độc quyền (`flock`) ngăn chạy chồng chéo hai bài test cùng lúc và lưu kết quả theo timestamp vào `benchmarks/manual_runs/` (không ghi đè các file benchmark chuẩn đã commit trong Git).

### 4.1. Chế độ mặc định (`inject` — bơm đơn thẳng vào mô phỏng đang chạy)
```bash
make test-3                     # Tạo & theo dõi 3 đơn (seed=42)
make test-5                     # Tạo & theo dõi 5 đơn (seed=42)
make test-10                    # Tạo & theo dõi 10 đơn (seed=42)

# Đổi seed bất kỳ để tạo tổ hợp trạm khác:
make test-5 TASK_SEED=781
```

### 4.2. Chế độ sạch hoàn toàn (`FRESH=1` — reset mô phỏng trước khi chạy test)
```bash
make test-3 FRESH=1
make test-5 FRESH=1 TASK_SEED=101
make test-10 FRESH=1 TASK_SEED=781
```

### 4.3. Xem tổng hợp kết quả các lần test thủ công gần đây
```bash
make test-summary
```

---

## 5. Sử dụng bảng Testing Tools tích hợp trên Dashboard

Trên trang **Live Map / Overview**, góc dưới có khối **Testing Tools** (mặc định **gập gọn** để giữ giao diện vận hành sạch sẽ):

1. Click vào tiêu đề **Testing Tools** để mở rộng.
2. Chọn số lượng đơn muốn bơm nhanh: **`+1`**, **`+3`**, **`+5`**, hoặc **`+10`** (kèm ô nhập `Seed` và bộ chọn `Scenario`).
3. Theo dõi trực tiếp:
   - Tiến độ hoàn thành đợt đơn đang chạy.
   - Bộ đếm sự kiện bất thường (va chạm, deadlock, lỗi docking).
4. Bấm **Export JSON** để tải báo cáo phiên kiểm thử về máy.
5. Bấm **Reset Session** (có hộp thoại xác nhận) khi muốn xóa sạch thống kê/đơn chờ trong phiên hiện tại.

---

## 6. Chạy các kịch bản chuyên sâu & bộ Unit Tests tự động

```bash
# 1. Toàn bộ unit tests Python + TypeScript (46/46 PASS)
make test

# 2. Kiểm tra cây TF đơn sở hữu cho toàn bộ 5 robot
make validate-tf FLEET_PROFILE=standard_5

# 3. Chạy lại bộ kịch bản tự chủ & Precision Docking (S1, S2, S3/S6, D8...)
python3 scripts/run_phase781_scenarios.py

# 4. Chạy kịch bản mục tiêu S4 (hành lang hẹp), S5 (rào chắn vật lý + mở lại bằng LiDAR), S7 (sạc chính xác), D3 (phục hồi góc lệch 56°)
python3 scripts/run_phase781_targeted_s4_s5_s7_dock.py

# 5. Chạy nghiệm thu E2E 10 đơn hoàn chỉnh (seed=781)
python3 scripts/run_phase781_final_10task_uat.py
```

---

## 7. Reset & Dừng hệ thống an toàn

```bash
# Reset sạch phiên mô phỏng 5 robot (dừng tiến trình cũ + khởi động lại nhanh)
make reset-sim

# Chỉ dừng mô phỏng ROS 2 / Gazebo (giữ container & Dashboard đang chạy)
make stop

# Dừng toàn bộ 3 container của riêng warehouse_amr_system (không ảnh hưởng project khác)
make down
```

### Xem log khi cần chẩn đoán nhanh
```bash
tail -f benchmarks/logs/sim_launch.log   # Log Gazebo + Nav2 + Open-RMF + Fleet Adapter
make logs                                # Log tổng hợp 3 container của dự án
```
