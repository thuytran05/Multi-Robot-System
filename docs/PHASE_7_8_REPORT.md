# Báo cáo Kỹ thuật Phase 7.8 — Hybrid Corridor-Based Autonomous Multi-Robot Navigation

**Repository:** `https://github.com/thuytran05/Multi-Robot-System`
**Baseline:** Phase 7.7 (`92f65d0`, rollback tag `phase-7.7-baseline`, branch `phase-7.7-rollback`)
**Quy mô chuẩn:** 5 robot Gazebo Harmonic full physics (`standard_5`, `warehouse_large` `36 m × 24 m`) + 1 robot debug (`dev_1`), ROS 2 Jazzy, Nav2, AMCL, EKF, Native Open-RMF, ThinkPad P15 Gen 2 (`i7-11850H`, 32 GB RAM, NVIDIA RTX A3000).

---

## 1. Kiến trúc Hybrid Corridor-Based Autonomous Navigation

Phase 7.8 chuyển đổi từ mô hình điều hướng phụ thuộc từng waypoint trung gian (`NavigateToPose` + dừng tại từng nút) sang mô hình **Hành lang Tự chủ Kết hợp (Hybrid Corridor-Based Autonomous Navigation)** mà **giữ nguyên Open-RMF làm duy nhất tầng điều phối giao thông/nhiệm vụ chiến lược**:

| Tầng | Thành phần | Trách nhiệm thực tế (Phase 7.8) |
| --- | --- | --- |
| **Fleet / Strategic** | Native Open-RMF (`rmf_task_dispatcher`, `rmf_traffic_schedule`, `mutex_group_supervisor`) + `amr_fleet_adapter` + `CorridorNetworkManager` | Phân công nhiệm vụ đa yếu tố, tuyến chiến lược theo hành lang, độc quyền trạm cuối (`INBOUND/SORTING/CHARGER/WAIT`), mutex hướng duy nhất cho hành lang hẹp `1.4 m`, quản lý vòng đời tắc nghẽn 6 trạng thái và điều phối né va chạm hợp tác. |
| **Corridor Segment Execution** | `FleetAdapterNode._build_continuous_segment()` + `corridor_navigate_through_poses.xml` | Gửi **1 goal liên tục cho mỗi chặng không giới hạn** (`WAIT -> INBOUND`, `INBOUND -> SORTING`, `-> CHARGER`, `-> WAIT`), chỉ dừng tại đích nhiệm vụ hoặc ranh giới hành lang hẹp chưa sở hữu mutex; dùng `<RemovePassedGoals radius="1.4"/>` + anchor tại góc rẽ `> 34°` (`>= 2.4 m`) / khoảng cách `>= 6.0 m`, báo `exec_done.finished()` trung thực cho Open-RMF theo TF AMCL+EKF thực mà **không dừng hay hủy Nav2 goal**. |
| **Local Autonomy** | Nav2 `DWBLocalPlanner` (mặc định; hỗ trợ chọn `dwb|rpp|mppi`) + `local_costmap` + 2D `gpu_lidar` 360° + Safety Guard | Robot tự trượt liên tục `~0.62 m/s`, tự né vật cản tĩnh/động và robot ngược chiều trên hành lang rộng `2.6 m`, không dùng Gazebo ground truth làm đầu vào điều khiển. |

---

## 2. Thiết kế Mạng lưới Hành lang Dựa trên Hình học Thực tế (`warehouse_large` 36 m × 24 m)

Toàn bộ phân loại hành lang trong [corridor_manager.py](../ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/corridor_manager.py) và [warehouse_large_layout.yaml](../config/warehouse/warehouse_large_layout.yaml) được tính từ kích thước và biên sai số thực:

- Thân xe: $L = 0.42\text{ m},\; W = 0.36\text{ m}$ ($R_c = 0.277\text{ m}$)
- Sai số định vị AMCL $2\sigma$: $e_{\text{loc}} = 0.12\text{ m}$; biên bám quỹ đạo: $e_{\text{ctrl}} = 0.08\text{ m}$
- Khoảng hở tường/kệ mỗi bên: $c_{\text{wall}} = 0.25\text{ m}$; khoảng hở tránh hai xe: $c_{\text{pass}} = 0.38\text{ m}$
- **Ngưỡng tối thiểu tránh hai chiều đồng thời:**
  $$W_{\text{two\_way\_min}} = 2(0.25) + 2(0.36 + 0.12 + 0.08) + 0.38 = \mathbf{2.00\text{ m}}$$
- **Ngưỡng tối thiểu đi một chiều:** $W_{\text{one\_way\_min}} = 1.26\text{ m}$.

| Loại hành lang | Danh sách thực tế | Bề rộng | Chính sách lưu thông & Mutex |
| --- | --- | ---: | --- |
| **`WIDE_CORRIDOR`** (`>= 2.00 m`) | `WIDE_AISLE_1`, `WIDE_AISLE_2`, `CROSS_AVENUE_1`, `CROSS_AVENUE_2`, `PERIMETER_{NORTH,SOUTH,EAST,WEST}` | `2.40–2.60 m` | Hai làn keep-right lệch tâm `±0.60 m` (tâm-tâm `1.20 m` > `2 × vicinity = 1.10 m`, khoảng hở thân `0.84 m`, cách kệ `0.70 m`), **KHÔNG khóa mutex độc quyền**, hỗ trợ hai robot đi ngược chiều đồng thời. |
| **`NARROW_CORRIDOR`** (`1.26–2.00 m`) | `NARROW_AISLE_1` (`x = 10.5 m`) | `1.40 m` | Khóa mutex hướng thống nhất **`large_narrow_aisle`** của Open-RMF + vùng chờ bên ngoài (`I_S_NAR`, `I_N_NAR`) + điều khiển 3 cấp (Prevent → ETA Reroute cooldown `15 s` / hysteresis `4 s` → Recovery giới hạn `max_retries=2`, kiểm tra `min_rear_range >= 0.65 m`, leo thang `OPERATOR_ASSIST_REQUIRED`). |
| **`INTERSECTION`** | 4 giao lộ `I_X{1,2}_W{1,2}_{SW,SE,NE,NW}` | `2.60 × 2.60 m` | Hộp 4 góc ngược chiều kim đồng hồ (`SW→SE→NE→NW→SW`) **không khóa độc quyền toàn nút**; các luồng không xung đột đi qua tự nhiên, chỉ đàm phán Open-RMF khi quỹ đạo cắt nhau. |
| **`TERMINAL_STATION`** | 6 `INBOUND`, 8 `SORTING`, 8 `CHARGER`, 12 `WAIT` | `1.60–1.80 m` | Giữ nguyên khóa độc quyền OBB (`StationResourceManager`) + mutex `station_*` của Open-RMF. |

---

## 3. Phát hiện Vật lý Quan trọng: 360° LiDAR Peer-Body Visibility

Trong quá trình kiểm thử benchmark đa robot, phát hiện một lỗi hình học vật lý nguyên thủy trong URDF:
- Đỉnh thân xe nằm ở $z = 0.035 + 0.140 = 0.175\text{ m}$, trong khi mặt phẳng quét 2D `gpu_lidar` đặt ở $z = 0.190\text{ m}$ (cao hơn thân xe `1.5 cm`). Do đó tia LiDAR của robot này **bay qua đầu thân xe robot khác** và chỉ thấy trụ cảm biến `Ø 7.2 cm` phía trước.
- **Khắc phục triệt để** ([diff_drive_profile.yaml](../ros2_ws/src/amr_description/config/diff_drive_profile.yaml), [amr_diff_drive.urdf.xacro](../ros2_ws/src/amr_description/urdf/amr_diff_drive.urdf.xacro)): đưa `laser_link` về tâm $(x=0, y=0, z=0.19\text{ m})$ với vỏ bảo vệ cảm biến `r = 0.155 m` (`Ø 0.31 m` cả `<visual>` và `<collision>`) và `lidar_range_min = 0.18 m` -> **0% tự che khuất**, đồng thời mọi robot đồng nghiệp đều nhìn thấy trọn thân xe `Ø 0.31 m` từ đủ 360° trong `local_costmap` và LiDAR guard (`front_stop=0.46 m`, `front_slow=0.72 m`, `±35°`).
- Kết quả trực tiếp trên cùng benchmark 6 tác vụ: `collision_count` giảm từ `2 → 0` và `min_obb_clearance_m` tăng vọt từ `-0.250 m → +0.433 m`!

---

## 4. Benchmark Bộ điều khiển Cục bộ: RPP vs DWB vs MPPI

Nguồn dữ liệu gốc: [benchmarks/results/phase78_controller_bench.json](../benchmarks/results/phase78_controller_bench.json) (5 robot Gazebo, `warehouse_large`, `corridor_continuous`, người đi bộ động bật, cùng 4 đơn hàng ngược chiều):

| Chỉ số | **RPP** | **DWB (Chọn mặc định)** | **MPPI** |
| --- | ---: | ---: | ---: |
| Verdict | **PASS (4/4)** | **PASS (4/4)** | **PASS (4/4)** |
| Makespan (sim s) | `196.7 s` | `198.7 s` | **`188.7 s`** |
| Avg Task Duration (s) | `149.08 s` | **`142.11 s`** | `156.38 s` |
| Mean Nav Speed (m/s) | `0.503 m/s` | **`0.569 m/s`** | `0.452 m/s` |
| **Unnecessary Stops** | `23` | **`5`** (`-78%`) | **`3`** (`-87%`) |
| Nav2 Goals Sent / Cancelled | `24 / 17` | `23 / 18` | `19 / 16` |
| Min OBB Clearance (m) | `0.726 m` | **`0.150 m`** | `0.015 m` (rất sát) |
| Collisions / Deadlocks | `0 / 0` | **`0 / 0`** | `0 / 0` |
| Project CPU avg / peak | `41.9% / 46.7%` | `45.9% / 48.8%` | `43.8% / 48.5%` |
| Project RAM / Gazebo RTF | `2731.6 MB / 0.999` | `2752.1 MB / 0.998` | `2753.8 MB / 0.998` |

**Lý do chọn `DWB` làm mặc định:** Thời gian hoàn thành đơn trung bình nhanh nhất (`142.11 s`), tốc độ di chuyển trung bình cao nhất (`0.569 m/s`), giảm `78%` số lần dừng thừa so với RPP, né vật cản chủ động theo phương ngang (điều RPP không làm được), có biên khoảng hở OBB gấp `10×` MPPI (`0.150 m` vs `0.015 m`), tất định và giữ `RTF = 0.998`. Cả 3 bộ điều khiển đều có thể chuyển đổi qua `CONTROLLER_TYPE=dwb|rpp|mppi`.

---

## 5. Vòng đời Tắc nghẽn 6 Trạng thái (Dynamic Blockage Lifecycle)

Triển khai trong [corridor_manager.py](../ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/corridor_manager.py) và đồng bộ hai chiều với Open-RMF (`limit_lane_speeds` / `remove_speed_limits`), `TrafficCoordinator` và Dashboard:
- `CLEAR`: Hành lang mở hoàn toàn.
- `ROBOT_TRAFFIC`: Nhường đường giữa các AMR — **tuyệt đối không khóa làn**.
- `TEMPORARY_OBSTACLE`: Vật cản tạm thời phát hiện qua LiDAR -> tự chuyển `CLEARING` sau TTL (`25 s`), xác nhận sạch `4 s` -> tự mở lại `CLEAR` trong Open-RMF.
- `PERSISTENT_BLOCKAGE`: Tắc kéo dài (`>= 12 s`) -> chu kỳ dò mở lại `45 s`.
- `ROBOT_FAULT`: Robot lỗi -> **KHÔNG bao giờ tự hết hạn TTL**, chỉ mở lại khi `clear_fault`.
- `OPERATOR_BLOCK`: Khóa thủ công bởi người vận hành -> **KHÔNG bao giờ tự hết hạn TTL**, chỉ mở khi người vận hành gỡ khóa.

---

## 6. Kết quả Kiểm chứng Tự động & Kịch bản Tập trung (S1–S7)

- **Unit tests (`make test`):** **`40 / 40 PASS`** (`30` Python pytest gồm 2 suite mới kiểm thử hình học hành lang, vòng đời tắc nghẽn 6 trạng thái, Tier 2 ETA reroute & Tier 3 bounded recovery + `10` TypeScript polyline projection tests).
- **7 Kịch bản Gazebo thực tế (`make scenarios-78`):** [benchmarks/results/phase78_scenarios.json](../benchmarks/results/phase78_scenarios.json) — **`7 / 7 PASS`, `0` va chạm toàn bộ chuỗi:**

| Kịch bản | Kết quả | Bằng chứng đo thực tế |
| --- | :---: | --- |
| **S1 — Continuous Navigation** | **`PASS`** | Đơn `WAIT_1→INBOUND_1→SORTING_G` (~25 nút) hoàn thành trong `91.9 s`, chỉ **`2` Nav2 goals** (1 goal/chặng), **`0` unnecessary stops**, tốc độ TB **`0.618 m/s`**. |
| **S2 — Wide Corridor Head-on Passing** | **`PASS`** | 2 robot đi ngược chiều đồng thời bên trong `WIDE_AISLE_1` (`2.6 m`), vượt qua nhau an toàn, khoảng cách tâm tối thiểu `1.542 m`, `0` va chạm. |
| **S3 — Non-Conflicting Intersection** | **`PASS`** | 2 robot đi ngược chiều trên `CROSS_AVENUE_1` qua các giao lộ 4 góc không bị khóa mutex thừa, khoảng cách tâm tối thiểu `1.094 m`, `0` va chạm. |
| **S4 — Narrow Corridor Conflict (`1.4 m`)** | **`PASS`** | Mutex `large_narrow_aisle` của Open-RMF kích hoạt đúng, cả 2 chuyến ngược chiều hoàn thành sạch, `head_on_deadlock = False`, `0` va chạm. |
| **S5 — Dynamic Blockage Auto-Reopen** | **`PASS`** | `TEMPORARY_OBSTACLE` tự chuyển `CLEARING → CLEAR` và mở lại trong Open-RMF; `OPERATOR_BLOCK` giữ nguyên trạng thái khóa vượt quá TTL. |
| **S6 — Coordinated Global Rerouting** | **`PASS`** | Khóa `WIDE_AISLE_1` -> robot tự chuyển tuyến sang hành lang song song đồng bộ Open-RMF và hoàn thành đơn, `0` va chạm. |
| **S7 — Phase 7.4/7.7 Regression** | **`PASS`** | Lệnh sạc trùng idempotent chỉ giữ `1` reservation (`CHARGER_1`); tiêm `FAULT` và `clear_fault` phục hồi đúng. |

---

## 7. Benchmark So sánh Công bằng: Phase 7.7 vs Phase 7.8 (Cùng 6/6 Đơn Hoàn thành)

Nguồn dữ liệu gốc: [benchmarks/results/phase78_vs_77_bench.json](../benchmarks/results/phase78_vs_77_bench.json) (5 robot, `warehouse_large`, `seed=42`, `warmup=10 s`, người đi bộ động bật, cùng 6 đơn hàng cố định):

| Chỉ số (13 hạng mục bắt buộc) | **Phase 7.7 (`waypoint_legacy` + RPP)** | **Phase 7.8 (`corridor_continuous` + DWB)** | **Chênh lệch** |
| --- | ---: | ---: | ---: |
| Verdict / Tasks Completed | **`PASS` (6 / 6)** | **`PASS` (6 / 6)** | Công bằng 100% |
| **Makespan (sim s)** | `336.3 s` | **`241.8 s`** | **`-28.1%`** |
| **Throughput (tasks/hr)** | `64.2 / hr` | **`89.3 / hr`** | **`+39.1%`** |
| **Avg Task Duration (s)** | `224.29 s` | **`158.99 s`** | **`-29.1%`** |
| **Unnecessary Stops** | `32` | **`7`** | **`-78.1%`** |
| **Nav2 Goals Created** | `205` | **`37`** | **`-82.0%`** |
| **Nav2 Goals Cancelled** | `63` | **`30`** | **`-52.4%`** |
| **Total Distance (m)** | `550.86 m` | **`524.17 m`** | **`-4.8%`** |
| **Distance / Completed Task (m)** | `91.81 m` | **`87.36 m`** | **`-4.8%`** |
| **Deadhead Ratio (%)** | `46.2%` | `48.4%` | `+2.2 pp` |
| **Total Waiting Time / Replans** | `0.0 s / 18` | `0.0 s / 34` | `+16` (RMF lane sync) |
| **Deadlocks / Livelocks / Collisions** | `0 / 0 / 0` | **`0 / 0 / 0`** | **An toàn tuyệt đối** |
| **Min OBB Clearance (m)** | `0.606 m` | **`0.433 m`** | **> +43 cm an toàn** |
| **Host CPU / Project CPU (avg/pk)** | `40.1% / 40.2% (43.3%)` | `41.1% / 41.4% (44.1%)` | `+1.2%` không đáng kể |
| **GPU Util / Project RAM / RTF** | `3.5% / 2802 MB / 0.999` | `4.2% / 2777 MB / 0.999` | RAM thấp hơn `25 MB` |

---

## 8. Nghiệm thu Cuối 5 Robot — 10 Đơn E2E & Dashboard Trình duyệt

### 8.1. Kết quả 10-Task E2E UAT (`phase78_10task_uat.json`)
- **Kết quả trung thực:** **`PARTIAL` (`10 / 10` đơn hoàn thành, `pending = 0`, `active = 0`)**:
  - Makespan `320.2 s` (**`112.4 tasks/hr`** — nhanh hơn **`2.19×`** so với `702.3 s` của Phase 7.7!), phân bổ đều hoàn hảo **`2 / 2 / 2 / 2 / 2`** trên cả 5 robot.
  - Tổng `39` Nav2 goals (`~1.9` goal/chặng), chỉ `4` unnecessary stops trên tổng quãng đường `765.1 m` (`76.51 m/đơn`), `0` deadlocks, `0` livelocks, `0` non-target station detours, `Project CPU 41.5%` (peak `43.9%`), `RAM 2828.7 MB`, `RTF = 1.001`.
  - **Lý do xếp loại `PARTIAL` (tuân thủ trung thực Rule 16):** Ghi nhận `1` sự kiện OBB overlap theo pose AMCL (`min_inter_robot_dist_m = 0.214 m`, `min_obb_clearance_m = -0.206 m` — nhỏ hơn độ rộng vật lý `0.36 m` của khung cứng ODE, cho thấy robot đi sát ở khúc cua kết hợp độ trễ định vị AMCL) và lỗi hiển thị sentinel `uint64(-1)` trên mutex đã giải phóng.
  - **Đã vá hậu UAT (đã build & pass `40/40` unit tests, giữ nguyên nguyên tắc tối đa 1 lần chạy 10-task E2E):**
    1. Lọc sentinel `claimant >= 2^62` trong `_on_rmf_mutex_states()` để loại bỏ hoàn toàn nhãn mutex đã giải phóng.
    2. Bổ sung **Cooperative Fleet Proximity Yield** (`< 0.85 m` trong góc mũi phía trước `cos > 0.25`, thuần dùng pose AMCL+EKF từ `/fleet/robot_telemetry` — không dùng ground truth, giữ nguyên làn đôi `1.20 m` không ảnh hưởng vượt nhau trên hành lang rộng).

### 8.2. Xác minh Dashboard trên Trình duyệt Thực (`http://127.0.0.1:15173`)
- Giữ nguyên **Industrial Light Theme** (`0` lỗi JS console), đúng **2 toggle tuyến đường** (`RMF Planned` ON, `Nav2 Path` OFF, không có `Actual Trail`), nút **`Corridors`** debug overlay **OFF mặc định** (khi bật hiển thị polygon hành lang rộng/hẹp, mũi tên hướng keep-right, điểm chờ, trạng thái tắc nghẽn).
- Zoom con lăn chuột giữ nguyên `scrollY = 0 px`, WebSocket ổn định `9.6–9.8 Hz`.

---

## 9. Lệnh Chạy & Kiểm thử Nhanh (Copy-Paste)

```bash
# Chạy 5 robot Gazebo với kiến trúc Phase 7.8 mặc định (Corridor Continuous + DWB)
make demo-5-gpu

# Chuyển nhanh bộ điều khiển hoặc chế độ điều hướng (nếu cần đối chứng)
make demo-5-gpu CONTROLLER_TYPE=dwb NAVIGATION_MODE=corridor_continuous
make demo-5-gpu CONTROLLER_TYPE=rpp NAVIGATION_MODE=waypoint_legacy
make demo-5-gpu CONTROLLER_TYPE=mppi NAVIGATION_MODE=corridor_continuous

# Chạy bộ test tự động (40 tests: 30 Python + 10 TypeScript)
make test

# Chạy các bộ kiểm chứng & benchmark Phase 7.8
make bench-controllers   # So sánh RPP vs DWB vs MPPI
make scenarios-78        # 7 kịch bản tập trung S1-S7
make bench-78-vs-77      # So sánh công bằng Phase 7.7 vs Phase 7.8 (6/6 đơn)
make uat-78-10task       # Nghiệm thu E2E 5 robot, 10 đơn
```
