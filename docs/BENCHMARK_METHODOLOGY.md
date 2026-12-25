# Phương pháp Benchmark Công bằng & Kết quả Đo chuẩn hóa (Phase 7.1)

## 1. Phê bình Phương pháp Benchmark Cũ (Baseline `29b3955`)

Kiểm toán các file `benchmarks/bench_*.json` và `scripts/run_benchmark.py` ở commit `29b3955` phát hiện 6 khiếm khuyết phương pháp luận khiến các con số cũ **không thể so sánh công bằng**:

1. **Khối lượng công việc và thời gian đo không đồng nhất:** `dev_1` chạy `2` task / `150 s`, `standard_5` chạy `5` task / `180 s`, `scale_10` Gazebo chạy `6` task / `110 s`, `scale_10` Lightweight chạy `8` task / `110 s`, `stress_20` chạy `10` task / `110 s`.
2. **Đánh đồng task chưa kịp xong khi hết giờ với task thất bại:** Công thức cũ `task_success_rate_pct = tasks_completed / tasks_dispatched` báo `dev_1` chỉ đạt `50.0%` và `standard_5` chỉ đạt `60.0%` mặc dù `0` task thất bại (các task còn lại vẫn đang vận chuyển bình thường khi hết cửa sổ đo).
3. **Không có giai đoạn warm-up chuẩn hóa:** Đẩy task ngay khi nhận gói `/fleet/state_json` đầu tiên, trước khi tất cả robot ổn định định vị và đăng ký RMF.
4. **Dùng giá trị tích lũy toàn phiên thay vì delta trong cửa sổ đo:** `total_distance_m` và `total_waiting_time_s` cộng dồn cả quãng đường phát sinh trước khi bắt đầu benchmark.
5. **Thiếu đối chiếu Ground Truth vật lý & thiếu giám sát tiến độ:** Không kiểm tra `/robot_XX/ground_truth_pose` (không phát hiện va chạm thực ở ngưỡng `< 0.50 m` và không đo sai số AMCL); chỉ ghi `deadlock_count` từ chu trình `wait_for` dẫn tới báo `0` deadlock khi 20 robot tắc cứng.
6. **Thiếu `commit_sha`:** Toàn bộ 5 file JSON cũ ghi `"commit_sha": "unknown"` vì `.git` không được mount vào container.

---

## 2. Thiết kế Phương pháp Benchmark Công bằng (Version `7.1-fair`)

`scripts/run_benchmark.py` đã được viết lại hoàn toàn với các điều kiện cố định và công bằng giữa mọi profile:

| Tham số chuẩn hóa | Giá trị cố định | Ý nghĩa |
| --- | --- | --- |
| **Seed ngẫu nhiên** | `TASK_SEED = 42` | Dòng đơn hàng (pickup, dropoff, priority) tái lập 100% |
| **Điều kiện sẵn sàng (Readiness Gate)** | Toàn bộ N robot `localization_ok == True` **VÀ** Open-RMF `participants_count >= N` | Đảm bảo không đo trong lúc AMCL/Nav2/RMF đang khởi động |
| **Thời gian Warm-up** | `12.0 s` cố định | Ổn định bộ lọc EKF/AMCL, costmap và đồng bộ schedule |
| **Khối lượng công việc (Workload)** | `10` đơn sorting, giãn cách đến `6.0 s` (`arrival_interval_s = 6.0`) | Tạo tải đầu vào đồng nhất xuyên suốt mọi cấu hình |
| **Cửa sổ đo (Measurement Window)** | `180.0 s` cố định | Cửa sổ so sánh công bằng; đo **delta** quãng đường, thời gian chờ, RMF itinerary/negotiation |
| **Định nghĩa Hoàn thành Task** | `status == COMPLETED` (đã xác minh `payload_picked_up=True` -> `payload_dropped_off=True` tại trạm đích) | Không đánh dấu hoàn thành sớm |
| **Tách bạch trạng thái khi hết giờ** | `tasks_completed`, `tasks_in_progress_at_cutoff`, `tasks_pending_at_cutoff`, `tasks_failed`, `tasks_cancelled` | Phân tách tuyệt đối giữa *chưa xong khi hết cửa sổ đo* và *thất bại* (`terminal_success_rate_pct = completed / (completed + failed)`) |
| **Kiểm toán Ground Truth (Chỉ đánh giá, Rule 9)** | Subscribe `/robot_XX/ground_truth_pose` | Đo độc lập `gt_physical_collisions (<0.50m)`, `gt_near_misses (<0.65m)`, `gt_min_inter_robot_dist_m`, và `amcl_localization_rmse_m` / `max_err_m` |
| **Giám sát bế tắc mở rộng** | `deadlock_cycle_count`, `no_progress_count`, `livelock_count`, `starvation_count` | Không bao giờ kết luận "không deadlock" chỉ từ 1 bộ đếm |
| **Lặp lại (Repeatability)** | 2 lần lặp độc lập (`trial=1`, `trial=2`) trên `standard_5` Gazebo | Kiểm chứng độ ổn định & phương sai đo |
| **Truy xuất nguồn gốc** | `commit_sha = ed1b444`, timestamp UTC, profile, layout, engine | Tái lập chính xác |

---

## 3. Kết quả Benchmark Công bằng Thực tế (Commit `ed1b444`, `seed=42`, `warmup=12s`, `10 tasks @ 6s`, `180s`)

### 3.1. Bảng A — Gazebo Harmonic Physics Simulation (Động học + LiDAR + IMU + EKF + AMCL + Nav2 + Open-RMF thật)

| Profile (Trial) | Layout | Robot | File JSON | TF Check | Done / In-Prog / Pend / Fail | Terminal Success | Throughput (task/min) | Avg Task Time (s) | Delta Dist (m) | GT Collisions / Near | GT Min Dist (m) | AMCL RMSE (m) | RMF Itins / Negs | RTF | CPU Avg (%) | RAM Peak (MiB) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `dev_1` (T1) | `20×15m` | 1 | `fair_dev_1_gazebo.json` | `PASS` (3) | `1 / 1 / 8 / 0` | `100.0%` | `0.33` | `97.50` | `74.62` | **`0 / 0`** | N/A | `0.1323` | `6 / 0` | **`1.000`** | `8.0%` | `6267.3` |
| `standard_5` (T1) | `20×15m` | 5 | `fair_standard_5_gazebo_t1.json` | `PASS` (15) | `4 / 3 / 3 / 0` | `100.0%` | **`1.33`** | `103.19` | `209.89` | **`0 / 0`** | `0.993` | `0.1045` | `49 / 0` | **`1.000`** | `36.4%` | `7999.5` |
| `standard_5` (T2) | `20×15m` | 5 | `fair_standard_5_gazebo_t2.json` | `PASS` (15) | `4 / 2 / 4 / 0` | `100.0%` | **`1.33`** | `97.69` | `210.56` | **`0 / 0`** | `0.721` | `0.1014` | `52 / 2 (2 ok)` | **`1.000`** | `32.3%` | `8002.0` |
| `scale_10_large` (T1) | `36×24m` | 10 | `fair_scale_10_large_gazebo.json` | `PASS` (30) | `1 / 6 / 3 / 0` | `100.0%` | `0.33`* | `121.00` | `276.19` | **`0 / 0`** | **`1.466`** | `0.1041` | `84 / 1 (1 ok)` | **`0.853`** | `92.6%` | `12188.0` |

*\*Ghi chú `scale_10_large` Gazebo: Do kho lớn hơn 2.9× diện tích (`36×24m`), quãng đường mỗi đơn dài hơn (`~45–55 m`, ~121 s/đơn) nên trong cửa sổ cố định `180 s` đã có `1` đơn hoàn thành và `6` đơn đang tích cực di chuyển (`276.19 m` tổng quãng đường, `10` đơn đã được RMF giao, `0` lỗi, `0` va chạm).*

**Đánh giá độ lặp lại (`standard_5` T1 vs T2):**
- Thông lượng giống hệt nhau: `1.33` vs `1.33 tasks/min` (`4` đơn xong trong `180 s`).
- Tổng quãng đường sai lệch `< 0.32%`: `209.89 m` vs `210.56 m`.
- Sai số định vị AMCL ổn định: `0.1045 m` vs `0.1014 m` RMSE.
- RAM đỉnh ổn định: `7999.5 MiB` vs `8002.0 MiB`; `RTF = 1.000` ở cả 2 lần lặp.
- `no_progress_count = 0`, `livelock_count = 0`, `deadlock_cycle_count = 0` trên toàn bộ Bảng A.

### 3.2. Bảng B — Lightweight Kinematic Scale Mode (Tách biệt hoàn toàn khỏi Gazebo Physics)

| Profile | Layout | Robot | File JSON | TF Check | Done / In-Prog / Pend / Fail | Terminal Success | Throughput (task/min) | Avg Task Time (s) | Delta Dist (m) | GT Collisions / Near | GT Min Dist (m) | RMF Itins / Negs | CPU Avg (%) | RAM Peak (MiB) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `scale_10` | `20×15m` | 10 | `fair_scale_10_compact_lightweight.json` | `PASS` (11) | `5 / 2 / 3 / 0` | `100.0%` | `1.67` | `85.55` | `231.20` | **`1 / 1`** (FAIL safety) | `0.006` | `114 / 3 (2 ok)` | `36.9%` | `6496.1` |
| **`scale_10_large`** | **`36×24m`** | **10** | `fair_scale_10_large_lightweight.json` | **`PASS` (11)** | **`4 / 4 / 2 / 0`** | **`100.0%`** | **`1.33`** | `122.75` | **`388.87`** | **`0 / 0`** | **`1.546`** | `88 / 0` | `41.4%` | `6280.6` |
| `stress_20` | `20×15m` | 20 | `fair_stress_20_compact_lightweight.json` | `PASS` (21) | **`0 / 4 / 6 / 0`** (Tắc cứng) | `N/A` | **`0.00`** | `0.00` | `37.01` | **`6 / 10`** (FAIL safety) | `0.000` | `93 / 6 (0 ok)` | `41.1%` | `8797.8` |
| **`stress_20_large`** | **`36×24m`** | **20** | `fair_stress_20_large_lightweight.json` | **`PASS` (21)** | **`4 / 4 / 2 / 0`** | **`100.0%`** | **`1.33`** | `122.75` | **`387.60`** | **`0 / 0`** | **`1.498`** | **`206 / 0`** | `36.7%` | `7027.1` |

---

## 4. Lệnh Tái lập Benchmark

```bash
# Chạy một benchmark chuẩn hóa trên hệ thống đang chạy (ví dụ standard_5 Gazebo)
docker compose --env-file .env -f docker/compose.yaml exec -T amr_ros bash -c \
  "source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && \
   python3 /workspace/scripts/run_benchmark.py --profile standard_5 --engine gazebo \
   --seed 42 --trial 1 --tasks 10 --arrival-interval-s 6.0 --warmup-s 12.0 --duration 180.0 \
   --output /workspace/benchmarks/repro_standard_5.json"
```
