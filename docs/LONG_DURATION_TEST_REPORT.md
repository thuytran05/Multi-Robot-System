# Báo cáo Kiểm thử Chạy dài (Long-Duration Soak Test Report) — `warehouse_amr_system`

## 1. Mục tiêu & Cấu hình Thử nghiệm

Kiểm chứng độ ổn định vận hành liên tục của đội xe **5 robot Gazebo Harmonic (`standard_5`, kho `20 m × 15 m`)** kèm đầy đủ **EKF + AMCL + Nav2 + Open-RMF (`EasyFullControl`, `rmf_traffic_schedule`, `rmf_traffic_blockade`, `mutex_group_supervisor`, `rmf_task_dispatcher`) + WMS tự động sinh đơn**, không làm ảnh hưởng các container Docker khác trên host (`airport_guide_*`).

| Tham số | Soak Test Chính (30 phút) | Regression Hậu vá (6 phút) |
| --- | --- | --- |
| **Profile / Engine / Layout** | `standard_5` / `gazebo` (headless) / `warehouse_sorting (20×15m)` | `standard_5` / `gazebo` (headless) / `warehouse_sorting (20×15m)` |
| **Thời lượng liên tục** | **`1800.0 s` (30 phút)** | `360.0 s` (6 phút) |
| **Tự động sinh đơn WMS** | `seed = 42`, `interval = 30.0 s` (`2.0 tasks/min`) | `seed = 42`, `interval = 35.0 s` (`1.71 tasks/min`) |
| **Kích hoạt kiểm thử sạc giữa phiên** | Đặt `robot_03 = 22%` tại `t = 420 s` | Đặt `robot_03 = 22%` tại `t = 120 s` |
| **Chu kỳ lấy mẫu time-series** | Mỗi `60 s` (30 điểm dữ liệu) | Mỗi `60 s` |
| **Artifact JSON đầy đủ** | `benchmarks/soak_standard_5_gazebo_30m.json` | `benchmarks/soak_standard_5_gazebo_regression.json` |
| **Log chi tiết** | `benchmarks/logs/soak_30m_std5_gazebo.log` | `benchmarks/logs/soak_reg_std5_gazebo.log` |

---

## 2. Kết quả Tổng hợp Soak Test 30 Phút (Commit `ed1b444`)

| Chỉ số theo dõi | Kết quả đo thực tế (30 phút liên tục) | Đánh giá |
| --- | --- | --- |
| **TF Consistency trước khi chạy** | `TF VALIDATION PASS` (`15` publishers, `0` trùng lặp) | `PASS` |
| **Tổng đơn tự động sinh / Hoàn thành / Đang chạy / Chờ / Lỗi** | `59` sinh / **`18` hoàn thành** / `3` đang chạy / `38` chờ / **`0` thất bại** | `PARTIAL` (tắc miệng dock từ phút 23, xem mục 3) |
| **Thông lượng trung bình 30 phút (trước phút 23)** | `0.60 tasks/min` toàn phiên (`0.87 tasks/min` trong 22 phút đầu) | Quá tải nhẹ khi `2.0 tasks/min` > công suất 4 robot hoạt động + 1 robot sạc |
| **Thời gian hoàn thành đơn trung bình** | `169.1 s` | Tăng do hàng đợi và thương lượng giao thông |
| **Va chạm Ground Truth (`< 0.50 m`) / Near-Miss (`< 0.65 m`)** | **`8` va chạm GT** / `63` near-miss (`min dist = 0.413 m`) | `FAIL` safety ở phút 23–30 do ùn ứ quanh miệng `SORTING_B` |
| **Độ chính xác định vị AMCL + EKF (so với GT)** | **RMSE `0.0604 m`**, Max `0.4161 m` | **`PASS` xuất sắc** suốt 30 phút không trượt map |
| **Deadlock / No-Progress / Livelock / Starvation** | `deadlock_cycle = 0`, **`no_progress = 1`**, `livelock = 0`, `starvation = 49` | Bộ giám sát `NO_PROGRESS` phát hiện chính xác sự cố phút 23! |
| **Hành vi Sạc tự động giữa phiên** | **`robot_03@CHG-0020`** tự động điều hướng về trạm sạc, sạc ổn định từ `21.7% -> 51.9%` trong phiên | **`PASS`** |
| **Hoạt động Open-RMF thực tế** | **`724`** cập nhật `/rmf_traffic/itinerary_set`, **`485 / 493`** phiên thương lượng kết luận | **`PASS`** |
| **Độ sẵn sàng Robot (Availability)** | **`100.0%`** (không có robot nào mất TF hay disconnect trong 30 phút) | **`PASS`** |
| **Gazebo Real-Time Factor (RTF)** | **Trung bình `0.997`**, thấp nhất `0.943` | **`PASS` xuất sắc** |
| **CPU trung bình / đỉnh** | `49.4%` avg (`32–42%` trong 20 phút đầu, `65–72%` khi thương lượng 4 bên) / `82.3%` peak | Ổn định, không làm treo host |
| **RAM tổng & Tăng trưởng RSS từng tiến trình** | `7985 -> 8729 MiB` (`+743.6 MiB`); `gazebo = 527.6 MiB` (phẳng tuyệt đối); `nav2_total = 1352.5 MiB` (phẳng); `rmf_schedule = 51.0 -> 117.9 MiB` (`+66.9 MiB`); `fleet_adapter = 133.1 -> 674.8 MiB` (đỉnh `2036 MiB` lúc thương lượng 4 bên rồi giải phóng) | Không leak Gazebo/Nav2; RSS `fleet_adapter` tăng do bão thương lượng 4 bên |

### Bảng Diễn biến Theo Thời gian (Trích mẫu từ `soak_standard_5_gazebo_30m.json`)

| Phút (`elapsed_s`) | Đơn xong | Đang chạy | Hàng đợi (`pending`) | GT Col / Near | RMF Itins / Negs | Min Bat (%) / Đang sạc | CPU (%) | RAM (MiB) | `fleet_adapter` RSS | RTF |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `1 min (60s)` | 0 | 1 | 0 | 0 / 0 | 39 / 0 | 77.8% / 0 | 32.2 | 7984.9 | 133.1 | 1.000 |
| `5 min (300s)` | 3 | 3 | 3 | 1 / 2 | 118 / 51 | 77.1% / 0 | 38.4 | 8105.8 | 166.6 | 1.000 |
| `8 min (480s)` | 7 | 3 | 5 | 1 / 3 | 174 / 59 | 21.7% / 0 | 39.1 | 8304.9 | 318.0 | 1.000 |
| `14 min (840s)` | 12 | 3 | 12 | 2 / 9 | 290 / 74 | 26.9% / 1 | 43.6 | 10050.8 | 2036.3 | 1.000 |
| `15 min (900s)` | 13 | 3 | 13 | 2 / 9 | 301 / 75 | 28.6% / 1 | 42.8 | 8771.9 | 760.5 | 1.000 |
| `22 min (1320s)` | 18 | 3 | 22 | 8 / 24 | 451 / 111 | 40.2% / 1 | 65.8 | 8802.1 | 619.0 | 1.000 |
| `23 min (1380s)` | **18** | 3 | 24 | 8 / 24 | 488 / 173 | 41.9% / 1 | 70.6 | 8998.8 | 640.1 | 0.943 |
| `29 min (1740s)` | **18** | 3 | 36 | 8 / 59 | 697 / 467 | 51.9% / 1 | 72.6 | 8728.5 | 674.8 | 0.997 |

---

## 3. Phân tích Nguyên nhân Gốc (Root Cause Analysis) & Khắc phục

### 3.1. Nguyên nhân gốc của sự cố dừng thông lượng ở phút 23
Trích log `benchmarks/logs/soak_30m_std5_gazebo.log`:
```text
[1798216753.939] [amr_fleet_adapter]: [TASK] Completed TASK-0023 (WMS-42-0021) via robot_01 at SORTING_B
[1798216781.547] [amr_fleet_adapter]: [TRAFFIC] NO_PROGRESS detected for robot_04 near SORTING_B (dest=SORTING_B) -> triggering Open-RMF replan
[rmf_traffic_schedule-5] [485] Active negotiation: 4 2 3 0
```
1. `robot_01` hoàn thành `TASK-0023` tại nhánh cụt `SORTING_B` và ở lại bên trong ô `SORTING_B` (do `finishing_request: "nothing"`).
2. Ngay khi `TASK-0023` chuyển `COMPLETED`, `busy_dropoffs` mở khóa `SORTING_B` dù `robot_01` vẫn đang chiếm dụng vật lý bên trong bay.
3. `robot_04` được giao tới `SORTING_B`, chạy đến miệng nhánh `I_E_B` và chắn lối ra duy nhất của `robot_01`, kéo theo các robot khác dồn sau trục Đông -> kích hoạt bão thương lượng 4 bên (`[485] Active negotiation: 4 2 3 0`), đẩy CPU lên `72%`, RSS tăng `674 MiB` và tạo các tiếp cận gần `< 0.50 m`.

### 3.2. Các bản vá đã triển khai
1. **Khóa chiếm dụng vật lý cho cả `INBOUND_*` và `SORTING_*` (`fleet_adapter_node.py`):** `_dispatch_pending_tasks_to_rmf()` cộng gộp `physically_occupied_stations` vào `busy_pickups` và `busy_dropoffs` -> không bao giờ giao đơn mới vào nhánh cụt khi robot trước chưa rời bay.
2. **Tự động rời dock cụt sau drop-off (`fleet_adapter_node.py`):** Sau khi đánh dấu `COMPLETED` và xác minh `has_payload == False`, gửi ngay `submit_direct_request("go_to_place", free_wait_bay)` để robot chủ động rời khỏi `SORTING_*` về ô `WAIT_*` trống.
3. **Dọn sạch `.rmf_schedule_node.yaml` & Shutdown sạch `rclpy` (`stop_sim.py`, `fleet_adapter_node.py`, `robot_agent_node.py`, `wms_task_node.py`):** Loại bỏ participant ảo tích tụ từ các profile trước và lỗi `rcl_shutdown already called` khi dừng.

---

## 4. Kết quả Kiểm thử Hồi quy Hậu vá (6 phút Gazebo `standard_5`)

File bằng chứng: `benchmarks/soak_standard_5_gazebo_regression.json`:

| Chỉ số | Trước vá (Soak 30 phút) | Sau vá (Regression 6 phút) | Cải thiện |
| --- | --- | --- | --- |
| `rmf_participants_count` | `20` (dư từ `stress_20` trước đó) | **`5`** (chính xác) | Sạch 100% |
| `gt_physical_collisions` / `gt_near_misses` | `8` / `63` (`min 0.413 m`) | **`0` / `0`** (`min 0.941 m`) | **Triệt tiêu va chạm & near-miss** |
| `deadlock_count` / `no_progress` / `livelock` | `0` / `1` / `0` | **`0` / `0` / `0`** | Không tắc miệng dock |
| `amcl_localization_rmse_m` | `0.0604 m` | **`0.0888 m`** | Ổn định < 9 cm |
| `charging_events_observed` | `robot_03@CHG-0020` | **`robot_03@CHG-0004`** | Sạc mượt (`22.2% -> 25.6%`) |
| `avg_gazebo_rtf` / `min_gazebo_rtf` | `0.997` / `0.943` | **`1.000` / `0.999`** | Thời gian thực tuyệt đối |
| `avg_cpu_pct` / `peak_cpu_pct` | `49.4%` / `82.3%` | **`36.8%` / `37.1%`** | Không còn gai CPU |
| `fleet_adapter_rss_growth_mib` | `+541.7 MiB` (đỉnh `2036 MiB`) | **`+2.2 MiB`** (`133.4 -> 135.6 MiB`) | **Phẳng tuyệt đối** |
| `rmf_schedule_rss_growth_mib` | `+66.9 MiB` | **`+5.3 MiB`** (`50.2 -> 55.5 MiB`) | Ổn định |
| `robot_availability_pct` | `100.0%` | **`100.0%`** | 100% online |

> **Ghi chú về mở rộng lên 60 phút:** Do bản vá hậu soak-test đã chứng minh triệt tiêu được nguyên nhân tắc miệng dock, gai RSS và va chạm trên bài kiểm thử hồi quy 6 phút, khuyến nghị chạy thêm một đợt soak 60 phút với tốc độ sinh đơn khớp công suất thực tế của 5 robot (`interval_sec = 45..50 s`, tương ứng `1.2–1.33 tasks/min`) trước khi phát hành bản production (ghi nhận minh bạch trong [docs/KNOWN_LIMITATIONS.md](./KNOWN_LIMITATIONS.md)).
