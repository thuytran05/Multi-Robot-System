# Hướng dẫn Kiểm thử Thủ công — `warehouse_amr_system` (Phase 7.9 Nav2-Native)

Tài liệu cung cấp quy trình **copy-paste trực tiếp** để vận hành, quan sát trên Dashboard/Gazebo GUI và tự kiểm thử đội xe **5 robot Gazebo full-physics chạy thuần Nav2 (`NavfnPlanner A*` + `MPPIController` + Straight Reverse Docking, KHÔNG dùng Open-RMF mặc định)** trên bản đồ **`warehouse_large` (`36 m × 24 m`, 22 trạm cân đối: 6 Inbound, 8 Sorting, 3 Chargers hàng Bắc `x=8,18,28`, 5 Waiting Bays hàng Nam `x=6,12,18,24,30`)**.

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
# Khởi chạy 5 robot Gazebo GPU Headless (Nav2-Native: NavFn A* + MPPI, ZERO RMF, 3C/5W cân đối)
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
1. Mặc định **Global Path** (nét liền theo màu riêng của 5 robot — dữ liệu thật từ `/<ns>/plan` của `NavfnPlanner A*` kèm dấu Target) đang **BẬT**; nút **Local Trajectory** (đường MPPI né vật cản cục bộ `/<ns>/optimal_trajectory`) đang **TẮT** (bật lên khi muốn debug MPPI). Toàn bộ nút RMF Planned / Corridors / Actual Trail đã được loại bỏ khỏi chế độ mặc định.
2. Quan sát 2 hàng trạm cân đối: **3 trạm sạc (`CHARGER_1..3`)** thẳng hàng ở cạnh Bắc (`x = 8, 18, 28 m`) và **5 ô chờ (`WAIT_1..5`)** thẳng hàng ở cạnh Nam (`x = 6, 12, 18, 24, 30 m`).
3. Click chọn một robot bất kỳ để xem ở cột Inspector:
   - `Global Planner: NavfnPlanner (A*)` · `Controller: MPPI`
   - `Docking State`: `NAVIGATING_TO_STATION -> PRE_DOCKING -> ALIGNING -> DOCKING -> DOCKED -> UNDOCKING` kèm sai số thực đo `(Δp, Δψ)`.
4. Cuộn chuột trực tiếp trên bản đồ để Zoom theo vị trí con trỏ (không làm cuộn trang web).
5. Khi chạy thử xong, luôn dừng mô phỏng bằng `make stop-sim` (hoặc `make stop`) để giải phóng CPU/GPU. *(Các script test tự động như `scripts/run_phase79_validation.py` luôn tự động chạy `make stop-sim` sau khi xong, trừ khi bạn đặt `KEEP_RUNNING=1`.)*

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
# 1. Toàn bộ unit tests Python + TypeScript (48/48 PASS)
make test

# 2. Kiểm tra cây TF đơn sở hữu cho toàn bộ 5 robot
make validate-tf FLEET_PROFILE=standard_5

# 3. Chạy bộ kiểm thử trọng tâm Phase 7.8.2 (Test C, A, D, B, E + E2E 5 robot / 5 đơn)
python3 scripts/run_phase782_validation.py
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
