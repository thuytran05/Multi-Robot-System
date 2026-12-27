# Báo cáo Kiểm thử & Benchmark Thực tế — `warehouse_amr_system`

> **Nguyên tắc Evidence-Based Reporting (Cập nhật Phase 7.1 — Independent System Audit & Hardening):** Mọi trạng thái (`PASS`, `PARTIAL`, `FAIL`, `BLOCKED`) và mọi chỉ số đo trong báo cáo này đều được trích xuất trực tiếp từ kết quả chạy thực tế trên máy phát triển **ThinkPad P15 Gen 2** (Intel Core i7-11850H 8C/16T, 31 GiB RAM, NVIDIA RTX A3000 6 GiB, Ubuntu 22.04.5 LTS, Docker 29.1.3, Compose 2.40.3), trên commit đã gia cố **`ed1b444`** và bản vá hậu soak-test. **Không có số liệu giả lập hay ước lượng.**

## 1. Môi trường & Phiên bản Phần mềm đã Kiểm chứng

- **Container Base:** `ros:jazzy` (Ubuntu 24.04 Noble, ROS 2 Jazzy Jalisco)
- **RMW:** `rmw_cyclonedds_cpp 2.2.4` + `config/rmf/cyclonedds.xml` (`ParticipantIndex=none`)
- **Simulator:** Gazebo Harmonic (`gz sim 8.16.0`, `ros-jazzy-ros-gz 1.0.25`)
- **Navigation & Localization:** `ros-jazzy-navigation2 1.3.14`, `ros-jazzy-robot-localization 3.8.4`
- **Open-RMF (Native Active Integration):** `ros-jazzy-rmf-fleet-adapter 2.7.3` (`EasyFullControl` + `mutex_group_supervisor`), `ros-jazzy-rmf-fleet-adapter-python 2.7.3`, `ros-jazzy-rmf-traffic-ros2 2.7.3` (`rmf_traffic_schedule`, `rmf_traffic_blockade`), `ros-jazzy-rmf-task-ros2 2.7.3` (`rmf_task_dispatcher`), `ros-jazzy-rmf-battery 0.3.1`, `ros-jazzy-rmf-building-map-tools 1.9.4`
- **Backend / Frontend:** FastAPI `0.115.6`, Uvicorn `0.34.0`, Pydantic `2.10.4`, React `18.3.1`, TypeScript `5.7.2`, Vite `6.0.3`
- **Seed mặc định:** `TASK_SEED=42`
- **Cô lập Host:** `airport_guide_backend` (`ROS_DOMAIN_ID=44`, port `8000`) và `airport_guide_frontend` (port `5173`) hoạt động liên tục (`Up 4 hours`) không bị ảnh hưởng trong suốt các phiên benchmark, soak test 30 phút và clean checkout.

## 2. Kết quả Kiểm thử Tự động (Unit, Consistency, API & WebSocket)

Lệnh chạy: `make test` (`pytest -v tests/` bên trong `warehouse_amr_ros`):

| Suite | Số test | Kết quả | Thời gian |
| --- | --- | --- | --- |
| `tests/test_warehouse_consistency.py` (`warehouse_sorting` 20×15m + `warehouse_large` 36×24m + 6 profiles) | 4 | `PASS` | — |
| `tests/test_traffic_and_tasks.py` (intersection, narrow-aisle mutex, deadlock, progress/no-progress/livelock/collision thresholds, seeded WMS, battery guard, pause/resume `IN_TRANSIT`, payload cancel guard, starvation aging) | 5 | `PASS` | — |
| `tests/test_backend_api.py` (toàn bộ REST endpoints + WebSocket `/ws`) | 2 | `PASS` | — |
| **Tổng cộng** | **11 / 11** | **`PASS`** | **0.64 s** |

- Frontend build & typecheck (`tsc --noEmit && vite build` trong `docker/frontend.Dockerfile`): **`PASS`**.
- ROS 2 workspace (`colcon build --symlink-install` toàn bộ 10 package): **`PASS` (`1.92–2.09 s`)**.

## 3. Kết quả 15 Kịch bản Bắt buộc + 4 Kiểm chứng Phase 7.1

| # | Kịch bản kiểm chứng | Chế độ kiểm chứng | Trạng thái | Bằng chứng đo thực tế (Sau Phase 7.1) |
| --- | --- | --- | --- | --- |
| 1 | Một robot tự định vị (AMCL+EKF, không dùng ground truth) và đến goal | Gazebo Harmonic (`dev_1`) | **`PASS`** | `validate_tf.py` PASS (3 pubs, cấm trùng); `Nav2 status=4, final_dist=0.14m, elapsed=9.3s`; AMCL RMSE `0.132 m` |
| 2 | Năm robot khởi động đồng thời, không xung đột TF/namespace | Gazebo Harmonic (`standard_5`) | **`PASS`** | `TF VALIDATION PASS` cho `robot_01..05` (đúng 15 publishers, 0 trùng lặp) |
| 3 | Năm robot nhận và thực hiện nhiệm vụ độc lập đồng thời qua Open-RMF | Gazebo Harmonic (`standard_5`) | **`PASS`** | `4/5` đơn hoàn thành trong `150s`, `0` GT collisions, `0` deadlocks, `5` RMF participants, `65` itineraries, `1/1` RMF negotiation |
| 4 | Hai robot đi qua cùng giao lộ | Unit + Gazebo 5 robot + RMF | **`PASS`** | `test_intersection_conflict_hold_and_release` PASS + RMF space-time negotiation (`2/2` concluded in fair T2) |
| 5 | Hai robot tiếp cận hành lang hẹp ngược chiều | Unit + RMF `mutex_group_supervisor` | **`PASS`** | `test_narrow_aisle_head_on_mutex` PASS + native RMF `mutex_group_supervisor` locking `narrow_aisle_{south,north}` |
| 6 | Robot gặp vật cản tĩnh chưa map (`pallet_south_01`) | Gazebo Harmonic (`dev_1`, `standard_5`) | **`PASS`** | Tránh pallet bằng LiDAR local costmap; đơn `INBOUND_1 -> SORTING_A` hoàn thành (`68.2s`) |
| 7 | Robot gặp vật cản động (`pedestrian_01`) | Gazebo Harmonic (`standard_5`) | **`PASS`** | Actor `pedestrian_01` tuần hoàn trong `warehouse_sorting.sdf`; `0` va chạm GT ở cả 2 trial chuẩn hóa |
| 8 | Nhiều task tự động (WMS seeded) | Unit + Gazebo 5 robot | **`PASS`** | `23` đơn sinh tự động trong `multi_5_e2e` và `59` đơn trong soak 30 phút (`seed=42`) |
| 9 | Robot pin thấp tự động đi sạc (độc quyền trạm sạc) | Gazebo Harmonic (`dev_1`, `standard_5`) | **`PASS`** | `dev_1`: `20% -> CHARGER -> CHARGING`; soak `standard_5`: `robot_03@CHG-0020` & regression `robot_03@CHG-0004` |
| 10 | Robot hoàn thành sạc và trở lại đội xe sẵn sàng | Gazebo Harmonic (`dev_1`) | **`PASS`** | Đạt `96.51%` (`>=95%`) -> mở khóa trạm sạc và chuyển về `IDLE` |
| 11 | Dashboard 9 trang tạo task và nhận dữ liệu thật từ hệ thống | Trình duyệt thật `127.0.0.1:15173` -> Gazebo 5 robot | **`PASS`** | Đủ 9/9 trang PASS, `0` lỗi JS console; tạo `UI-AUDIT-01` từ UI -> `robot_01` thực hiện qua `compose.dispatch-0` -> `COMPLETED` (`84.0s`, `payload_picked_up=true`, `payload_dropped_off=true`); WS reconnect PASS |
| 12 | Stop Fleet & Resume Fleet hoạt động trong simulation | Gazebo (`dev_1`, `standard_5`) + UI | **`PASS`** | `all_stopped=True, all_resumed=True` cho 1 robot và 5 robot (sau vá grace window) + xác minh nút UI |
| 13 | Clean checkout & restart theo đúng `docs/INSTALLATION.md` | Clean clone `/tmp/warehouse_amr_clean_audit` | **`PASS`** | `ROS_DOMAIN_ID=88`, ports `18180/15273`: `make check-env`, `up`, `build-ros`, `test` (`11/11`), `dev_1` TF `PASS`, `clean-project`; `airport_guide_*` nguyên vẹn |
| 14 | Thay đổi số lượng robot & kích thước kho thuần túy qua YAML | `dev_1`, `standard_5`, `scale_10_large`, `stress_20_large` | **`PASS`** | Chuyển giữa `1/5/10/20` robot và kho `20×15m` / `36×24m` không sửa mã nguồn lõi |
| 15 | Scale test lên 10 và 20 robot trong giới hạn tài nguyên | Gazebo (10) & Lightweight (10, 20) trong `warehouse_large` | **`PARTIAL`** | `scale_10_large` Gazebo PASS (`30` TF, `RTF=0.853`, CPU `92.6%`, `0` GT collisions, `min dist 1.466m`); `stress_20_large` Lightweight PASS (`21` TF, `20` RMF participants, `0` GT collisions, `min dist 1.498m`, `1.33 tasks/min`). 20 robot Gazebo vượt quá CPU 16 luồng của laptop |
| A1 | Kiểm toán tích hợp Open-RMF thực tế | Live ROS 2 graph + task trace | **`PASS`** | Xem [docs/OPEN_RMF_INTEGRATION_AUDIT.md](./OPEN_RMF_INTEGRATION_AUDIT.md) |
| A2 | Soak test Gazebo 5 robot liên tục 30 phút + vá & regression 6 phút | Gazebo Harmonic (`standard_5`) | **`PARTIAL -> PASS (reg)`** | 30 phút chạy ổn (`RTF=0.997`, `100%` availability, AMCL RMSE `0.0604m`, `18` đơn), phát hiện tắc miệng dock phút 23 -> đã vá -> regression 6 phút đạt `0` GT collisions, `0` near-miss (`min 0.941m`), `RTF=1.000`, RSS phẳng (`+2.2 MiB`). Xem [docs/LONG_DURATION_TEST_REPORT.md](./LONG_DURATION_TEST_REPORT.md) |

## 4. Tóm tắt Kết quả Benchmark Công bằng (Version `7.1-fair`, Commit `ed1b444`)

Tất cả các phép đo dưới đây dùng **cùng điều kiện công bằng**: `seed = 42`, `warmup = 12.0 s`, `10` đơn giãn cách `6.0 s`, cửa sổ đo `180.0 s`, kiểm toán va chạm & sai số AMCL bằng `/robot_XX/ground_truth_pose` (chỉ phục vụ đánh giá). Chi tiết phương pháp xem [docs/BENCHMARK_METHODOLOGY.md](./BENCHMARK_METHODOLOGY.md) và [docs/SCALABILITY_REPORT.md](./SCALABILITY_REPORT.md).

### 4.1. Bảng A — Gazebo Harmonic Physics Simulation

| Profile (Trial) | Layout | Robot | File kết quả | TF Check | Done / In-Prog / Pend / Fail | Throughput (task/min) | Delta Dist (m) | GT Collisions / Near | GT Min Dist (m) | AMCL RMSE (m) | RMF Itins / Negs | RTF | CPU Avg (%) | RAM Peak (MiB) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `dev_1` (T1) | `20×15m` | 1 | `benchmarks/fair_dev_1_gazebo.json` | `PASS` (3) | `1 / 1 / 8 / 0` | `0.33` | `74.62` | **`0 / 0`** | N/A | `0.1323` | `6 / 0` | **`1.000`** | `8.0%` | `6267.3` |
| `standard_5` (T1) | `20×15m` | 5 | `benchmarks/fair_standard_5_gazebo_t1.json` | `PASS` (15) | `4 / 3 / 3 / 0` | **`1.33`** | `209.89` | **`0 / 0`** | `0.993` | `0.1045` | `49 / 0` | **`1.000`** | `36.4%` | `7999.5` |
| `standard_5` (T2) | `20×15m` | 5 | `benchmarks/fair_standard_5_gazebo_t2.json` | `PASS` (15) | `4 / 2 / 4 / 0` | **`1.33`** | `210.56` | **`0 / 0`** | `0.721` | `0.1014` | `52 / 2 (2 ok)` | **`1.000`** | `32.3%` | `8002.0` |
| `scale_10_large` (T1) | `36×24m` | 10 | `benchmarks/fair_scale_10_large_gazebo.json` | `PASS` (30) | `1 / 6 / 3 / 0` | `0.33` | `276.19` | **`0 / 0`** | **`1.466`** | `0.1041` | `84 / 1 (1 ok)` | **`0.853`** | `92.6%` | `12188.0` |

### 4.2. Bảng B — Lightweight Kinematic Simulation (Tách biệt khỏi Gazebo Physics)

| Profile | Layout | Robot | File kết quả | TF Check | Done / In-Prog / Pend / Fail | Throughput (task/min) | Delta Dist (m) | GT Collisions / Near | GT Min Dist (m) | RMF Itins / Negs | CPU Avg (%) | RAM Peak (MiB) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `scale_10` | `20×15m` | 10 | `benchmarks/fair_scale_10_compact_lightweight.json` | `PASS` (11) | `5 / 2 / 3 / 0` | `1.67` | `231.20` | `1 / 1` | `0.006` | `114 / 3` | `36.9%` | `6496.1` |
| **`scale_10_large`** | **`36×24m`** | **10** | `benchmarks/fair_scale_10_large_lightweight.json` | **`PASS` (11)** | **`4 / 4 / 2 / 0`** | **`1.33`** | **`388.87`** | **`0 / 0`** | **`1.546`** | `88 / 0` | `41.4%` | `6280.6` |
| `stress_20` | `20×15m` | 20 | `benchmarks/fair_stress_20_compact_lightweight.json` | `PASS` (21) | `0 / 4 / 6 / 0` | `0.00` | `37.01` | `6 / 10` | `0.000` | `93 / 6 (0 ok)` | `41.1%` | `8797.8` |
| **`stress_20_large`** | **`36×24m`** | **20** | `benchmarks/fair_stress_20_large_lightweight.json` | **`PASS` (21)** | **`4 / 4 / 2 / 0`** | **`1.33`** | **`387.60`** | **`0 / 0`** | **`1.498`** | **`206 / 0`** | `36.7%` | `7027.1` |

## 5. Tài liệu Kiểm toán Phase 7.1 Liên quan
- [docs/SYSTEM_AUDIT.md](./SYSTEM_AUDIT.md)
- [docs/OPEN_RMF_INTEGRATION_AUDIT.md](./OPEN_RMF_INTEGRATION_AUDIT.md)
- [docs/BENCHMARK_METHODOLOGY.md](./BENCHMARK_METHODOLOGY.md)
- [docs/SCALABILITY_REPORT.md](./SCALABILITY_REPORT.md)
- [docs/LONG_DURATION_TEST_REPORT.md](./LONG_DURATION_TEST_REPORT.md)
- [docs/KNOWN_LIMITATIONS.md](./KNOWN_LIMITATIONS.md)


---

## 10. Kết quả Kiểm thử & Nghiệm thu Phase 7.2 + Tăng tốc GPU NVIDIA (2026-12-26)

Chi tiết đầy đủ xem tại [docs/PHASE_7_2_REPORT.md](./PHASE_7_2_REPORT.md), [docs/USER_ACCEPTANCE_TEST.md](./USER_ACCEPTANCE_TEST.md) và [docs/GPU_ACCELERATION.md](./GPU_ACCELERATION.md).

### 10.1. Bộ kiểm thử tự động & Hardening (`make test`)
- **Kết quả:** **14 / 14 PASSED** (`1.04s`) — bổ sung `tests/test_rmf_hardening.py` (kiểm toán 2D OBB SAT cho khung `0.42m × 0.36m`, thống kê hoàn thành đơn theo từng robot, kiểm tra `<scene>` & `<gui>` camera trên SDF kho).

### 10.2. Soak Test 30 phút + Burst (Phase 7.2 — Hiệu đính trung thực theo JSON gốc)
- **File bằng chứng:** `benchmarks/results/phase72_soak_30min.json` (**`verdict: PARTIAL`**) & `benchmarks/results/p0_continuous_uat.json` (**`verdict: FAIL`** — 15/20 hoàn thành trong timeout 600s, `75.0%` completion rate).
- **Thời gian thực đo soak:** `1800.9s` wall / `1800.8s` sim (**RTF = `1.000`** xuyên suốt 30 phút).
- **Thống kê nhiệm vụ (phân biệt rõ completion rate vs success rate):** Tổng tạo **49 đơn**, hoàn thành **36 đơn** (`completion_rate = 73.5%`, `finished_success_rate = 100.0%`), **3 active**, **10 pending** (backlog do Auto WMS 30s > thông lượng 4 robot), `0` fail, `0` cancel (`robot_01: 13`, `robot_02: 6`, `robot_03: 12`, `robot_04: 5`; `robot_05` sạc tại `CHARGER_4` không tranh bid nhưng chưa đạt 95% ở tốc độ sạc 1× trong 30 phút). Ghi nhận **3 `abnormal_idle_events`** tại `WAIT_4`/`WAIT_5` (chưa có trường `idle_reason` runtime ở Phase 7.2) và `robot_04` kết thúc tại `IDLE@SORTING_A`.
- **An toàn & Giao thông:** `0` va chạm Center (`min 0.530 m`), `0` va chạm OBB (`min OBB clearance 0.065 m`), `0` deadlock, `0` no-progress, `0` livelock; **413** Open-RMF itinerary updates, **8 / 8** RMF negotiations thành công.
- **Tài nguyên:** CPU `43.2%` avg (`65.0%` peak), GPU `3.6%` avg (`5.0%` peak), VRAM phẳng **`104 MiB`**, RAM `6.39 -> 6.88 GB` (`+0.49 GB` ổn định), Robot availability **`100.0%`**.

### 10.3. Benchmark Công bằng CPU Headless vs NVIDIA GPU Headless (`seed=42`, `45s`)
- **File bằng chứng:** `benchmarks/results/gpu_vs_cpu_benchmark.json`
- **1 robot (`dev_1`):** CPU avg `10.7% -> 7.2%` (**-32.7%**), CPU peak `14.7% -> 7.5%` (**-49.0%**), `RTF = 0.998`, `100 MiB VRAM`, LiDAR `10.001 Hz` (`std dev 0.21 ms`).
- **5 robots (`standard_5`):** CPU avg `37.4% -> 34.5%`, CPU peak `41.1% -> 35.4%` (**-13.9%**), `RTF = 0.999`, `104 MiB VRAM`, `0` va chạm.
- **10 robots (`scale_10_large`, `36×24m`):** CPU software (`llvmpipe`) quá tải không boot kịp; **NVIDIA GPU Headless EGL boot đủ 10 robot trong `35.6s`, đạt `RTF = 0.848`, `108 MiB VRAM`, `0` va chạm (`min 1.491 m`)**.
- **20 robots (`stress_20_large`, `36×24m`):** Cả CPU và GPU đều chạm trần CPU 8 nhân do 20 stack Nav2/AMCL/EKF/DDS (khuyến nghị giữ `SIM_ENGINE=lightweight` cho 20 robot trên laptop 8 nhân).

### 10.4. Xác minh Thực tế Gazebo GUI 3D & Dashboard 60 FPS
- **Gazebo GUI 3D (`make demo-5-gui`):** `glxinfo` xác nhận `NVIDIA RTX A3000 Laptop GPU` (OpenGL 4.6), `nvidia-smi` xác nhận `gz sim server` (79 MiB) + `gz sim gui` (300 MiB), ảnh chụp X11 thực tế `benchmarks/results/gazebo_gui_5robots_live.png` hiển thị rõ kho 3D, kệ, trạm và robot di chuyển ở `100.00% RTF`.
- **Dashboard 60 FPS (`http://127.0.0.1:15173`):** Đo thực tế trên trình duyệt đạt **60 FPS** (`9.6–9.9 Hz` WebSocket), 5 màu định danh cố định nhất quán trên tất cả các trang, phân tách 3 lớp quỹ đạo (RMF Planned / Nav2 Path / Actual Trail), đầy đủ highlight/dim/zoom/pan/fit/clear trails, **0 lỗi console / HTTP**.

---

## 11. Kết quả Nghiệm thu Cuối cùng Phase 7.3 + Supplementary Requirements (2026-12-26)

Chi tiết đầy đủ xem tại [docs/PHASE_7_3_REPORT.md](./PHASE_7_3_REPORT.md) và [docs/DASHBOARD_RENDERING_ARCHITECTURE.md](./DASHBOARD_RENDERING_ARCHITECTURE.md).

### 11.1. Kiểm thử Tự động (`make test`)
- **Kết quả:** **`22 / 22 PASS`** (`14/14` Python pytest bao gồm kiểm tra thông suốt 34 trạm `warehouse_large` `36m × 24m` + `8/8` Node TypeScript unit tests `frontend/src/utils/pathProjection.test.ts`).

### 11.2. Vòng đời 20 Đơn Cố định + Chu kỳ Sạc Đầy (5 Robot GPU Gazebo trên `warehouse_large`)
- **File bằng chứng:** `benchmarks/results/phase73_20task_uat.json` (**`verdict: PASS`**)
- **Kết quả:** Chính xác **`20 / 20`** mã đơn duy nhất hoàn thành (`completion_rate = 100.0%`, `finished_success_rate = 100.0%`), `exact_failed_ids = []`, `exact_missing_ids = []`, `duplicate_execution_ids = []`, `final_pending_tasks = 0`, `final_active_tasks = 0`, thời lượng `1218.2 s` wall / `1217.4 s` sim (**`RTF = 0.999`**).
- **Theo từng robot & sạc:** `robot_01: 5`, `robot_02: 4`, `robot_03: 5`, `robot_04: 5`, `robot_05: 1` (sạc đầy `>= 94%` với cấu hình test riêng `standard_5_charge_test.yaml`, sau đó quay lại nhận và hoàn thành `TASK-0007`).
- **Vacate & Chẩn đoán:** `0` robot đứng lại tại `SORTING_*` (`vacate_observed_robots = [robot_01..05]`); **`0` sự kiện `UNKNOWN` IDLE** (`WAITING_RMF_ASSIGNMENT: 149`, `MOVING_TO_WAITING_BAY: 128`, `NO_ELIGIBLE_TASK: 107`, `CHARGING: 98`, `RMF_NEGOTIATION: 69`, `LOW_BATTERY: 34`, `NAVIGATION_BLOCKED: 7`).
- **An toàn & Native Open-RMF:** `0` va chạm Center (`min 0.529 m`), `0` va chạm OBB (`min OBB clearance 0.013 m`, `9 near_miss`), `0` deadlock, `0` livelock (`1` `no_progress` tự phục hồi qua RMF replan); `5` RMF participants, **`305` itinerary updates**, **`81 / 82` negotiations**.

### 11.3. CPU Profiling theo Node & Benchmark `warehouse_large` (`36 m × 24 m`, `seed=42`)
- **File bằng chứng:** `benchmarks/results/phase73_cpu_profile_and_bench.json`
- **`dev_1` GPU Headless:** boot `8.1 s`, `RTF = 1.001`, CPU `7.9% avg / 12.5% peak`, RAM `5.48 GB`, GPU `1.0% / 100 MiB`, LiDAR `10.0 Hz`, `0` va chạm.
- **`standard_5` GPU Headless:** boot `12.1 s`, **`RTF = 1.000`**, CPU **`36.2% avg / 45.6% peak`**, RAM `7.22 GB`, GPU `2.5% / 104 MiB`, LiDAR `8.0 Hz`, `0` va chạm (`53` itineraries, `2` negotiations).
- **`standard_5` CPU Headless Fallback:** boot `14.1 s`, `RTF = 1.000`, CPU `43.8% avg / 57.1% peak` (NVIDIA GPU offload giảm **-17.4% CPU avg / -20.1% CPU peak**).

### 11.4. Kiểm chứng Trực quan Live Map 2 Lớp & Chiếu Đoạn Polyline (Trình duyệt thật)
- **Ảnh bằng chứng:** `benchmarks/results/dashboard_warehouse_large_60fps.png`
- **Kết quả:** **`60 FPS · 9.8–9.9 Hz` WebSocket** trên `warehouse_large` với 5 robot Gazebo chạy thật; loại bỏ hoàn toàn đường nhiễu nền kho (base lanes, narrow aisle cam, patrol đỏ, waypoint dots) và Actual Trail; chỉ giữ 2 lớp độc lập **RMF Planned (nét đứt, ON mặc định)** và **Nav2 Path (nét liền, OFF mặc định)** rút ngắn liên tục từng khung hình không bị kéo ngược ra sau robot; hiển thị `Diagnostic Reason` sống động; **0 lỗi console / HTTP**.

---

## 12. Kết quả Nghiệm thu Phase 7.4 — Quản lý Tài nguyên Trạm Sạc & Ô Chờ (2026-12-26)

Chi tiết đầy đủ xem tại [docs/PHASE_7_4_REPORT.md](./PHASE_7_4_REPORT.md) và [docs/CHARGING_RESOURCE_MANAGEMENT.md](./CHARGING_RESOURCE_MANAGEMENT.md).

### 12.1. Bộ kiểm thử tự động (`make test`)
- **Kết quả:** **`28 / 28 PASS`** (`20/20` Python pytest gồm 6 suite mới trong `tests/test_resource_manager.py` + `8/8` Node TypeScript polyline projection tests).

### 12.2. Kiểm thử Tập trung (Tests 1–6) + Nghiệm thu Cuối 10 Đơn Hàng (5 Robot GPU Gazebo trên `warehouse_large`)
- **File bằng chứng:** `benchmarks/results/phase74_charging_uat.json` (**`verdict: PASS`**) & ảnh trình duyệt `benchmarks/results/dashboard_phase74_charging.png`
- **TF Validation:** **`PASS`** (15 single-owner TF publishers).
- **Focused Tests (7/7 PASS):**
  - `Test 6a` (Idempotent 3× `Send to Charger`): **`PASS`** (1 tác vụ `CHG-0001` duy nhất tại `CHARGER_7`).
  - `Test 6b` (`stop_robot` khi đang sạc): **`PASS`** (đã vá triệt để SIGSEGV `-11` pybind11; `CHARGER_7` chuyển `BLOCKED` với `occupied_by=robot_05`).
  - `Test 1` (Đúng kịch bản lỗi người dùng): **`PASS`** (`robot_05` sạc đầy tại `CHARGER_7` trạng thái `VACATING` -> `robot_02` được cấp `CHARGER_3`, không bị đẩy vào `CHARGER_7`).
  - `Test 2` (Post-charge auto-vacate & giải phóng theo OBB footprint): **`PASS`** (`robot_05` tự về `WAIT_12`, `CHARGER_7` chỉ chuyển `AVAILABLE` tại khoảng cách `1.20 m`).
  - `Test 3` (Yêu cầu sạc đồng thời): **`PASS`** (`robot_01 -> CHARGER_1`, `robot_03 -> CHARGER_5`).
  - `Test 4` (Hết trạm sạc -> hàng đợi ưu tiên -> tự động cấp khi mở khóa): **`PASS`** (`success=false, WAITING_FOR_CHARGER` -> tự cấp `CHARGER_2`).
  - `Test 5` (Khóa toàn bộ 10 ô `WAIT_*` trống): **`PASS`** (`0` vi phạm, không fallback vào ô đang bận).
- **Final E2E 10-Task UAT (`status: PASS`):**
  - Chính xác **`10 / 10`** mã đơn duy nhất (`P74-UAT-01..10`) hoàn thành (`100.0%`), `final_pending_tasks = 0`, `final_active_tasks = 0`, **`RTF = 1.000`** (`688.2 s / 688.5 s`).
  - Cả chu kỳ sạc tự động (`robot_05`) lẫn sạc thủ công (`robot_02`) hoàn tất & tự rời trạm; **`8/8` trạm sạc `AVAILABLE`**, **`0`** robot kẹt dock, **`0`** vi phạm invariant, **`0`** `UNKNOWN` IDLE.
  - **`0` va chạm Center**, **`0` va chạm OBB**, **`0` deadlock**, **`0` no-progress**, **`0` livelock**, `min_obb_clearance = 0.094 m`, `near_miss = 1`; `266` RMF itineraries, **`6/6` RMF negotiations**.

---

## 13. Kết quả Nghiệm thu Phase 7.5 — Industrial Light Theme, Tuyến Toàn Hành trình & Profiling Hiệu năng Runtime (2026-12-26)

Chi tiết đầy đủ xem tại [docs/PHASE_7_5_REPORT.md](./PHASE_7_5_REPORT.md), [docs/RUNTIME_PERFORMANCE_PROFILING.md](./RUNTIME_PERFORMANCE_PROFILING.md) và [docs/DASHBOARD_RENDERING_ARCHITECTURE.md](./DASHBOARD_RENDERING_ARCHITECTURE.md).

### 13.1. Bộ kiểm thử tự động (`make test`)
- **Kết quả:** **`34 / 34 PASS`** (`24/24` Python pytest gồm 4 suite mới trong `tests/test_route_and_resources.py` cho `build_mission_leg_route` & `SystemResourceMonitor` + `10/10` Node TypeScript tests `frontend/src/utils/pathProjection.test.ts`).

### 13.2. Benchmark CPU Đối chứng Trước & Sau (`standard_5`, `warehouse_large`, GPU Headless, `seed=42`)
- **File bằng chứng:** `benchmarks/results/phase75_cpu_before.json` (`d4d8aa3`) vs `benchmarks/results/phase75_cpu_after.json` (Phase 7.5).
- **Xác nhận không có CPU regression ở Phase 7.4:** Project CPU riêng của dự án đạt `41.5%` (Phase 7.3) vs `41.6%` (Phase 7.4) — số ~50% trước đó là **Host CPU tổng** (gồm `+8–12%` từ các tiến trình khác trên máy).
- **Cải thiện đo được sau Phase 7.5 (giữ nguyên 100% an toàn Phase 7.4):**
  - **Gazebo RTF:** **`1.000`** (`ACTIVE`), `0` va chạm Center/OBB.
  - **REST Snapshot Size:** giảm **`-28.2%` IDLE** (`41,340 -> 29,669 B`) và **`-20.7%` ACTIVE** (`48,390 -> 38,380 B`); 9/10 khung WS 10 Hz lược bỏ `events`/`throughput_history` lặp lại.
  - **Backend Uvicorn CPU:** giảm **`-21.1%` IDLE** (`3.8% -> 3.0%` core) và **`-31.6%` ACTIVE** (`3.8% -> 2.6%` core).
  - **Host CPU Peak ACTIVE:** giảm **`-10.1 pp`** (`68.1% -> 58.0%`); Project CPU Peak giảm **`-1.2 pp`** (`46.8% -> 45.6%`).

### 13.3. Nghiệm thu Cuối 10 Đơn hàng E2E + Toàn vẹn Tuyến đường + Hồi quy Trạm Sạc
- **File bằng chứng:** `benchmarks/results/phase75_10task_uat.json` (**`verdict: PASS`**) & ảnh trình duyệt `benchmarks/results/dashboard_phase75_light_theme.png`.
- **TF Validation & `/api/resources` 1 Hz:** Cả hai **`PASS`** (`701` mẫu 1 Hz trong cửa sổ 30 phút, tách bạch Host CPU `55.0%` vs Project CPU `44.3%`, GPU `3.8%`, VRAM `104 MiB`, RTF `0.999`).
- **Toàn vẹn tuyến đường (`route_integrity: PASS`):** **`1,477 / 1,477`** mẫu điều hướng có đuôi `mission_route` khớp `mission_destination_xy` (`0` sai lệch) trên đủ 4 chặng (`pickup_inbound: 530`, `dropoff_sorting: 624`, `charger: 108`, `wait_bay: 215`); `nav2_path_live_samples = 1,496`.
- **10-Task E2E & Hồi quy Phase 7.4 (`status: PASS`):** Chính xác **`10 / 10`** mã đơn (`P75-01..P75-10`) hoàn thành (`100.0%`), `final_pending_tasks = 0`, `final_active_tasks = 0`, **`RTF = 1.000`** (`671.2 s / 670.9 s`), cả `robot_05` auto-charge (`CHARGER_7`) và `robot_02` idempotent manual charge (`CHARGER_8`) hoàn tất & tự rời về `WAIT_*`, **`8/8` trạm sạc `AVAILABLE`**, **`0` vi phạm invariant**, **`0` `UNKNOWN` IDLE**, **`0` va chạm Center/OBB** (`min_obb_clearance = 0.173 m`), `0` deadlock/no-progress/livelock, `232` RMF itineraries, **`4/4` negotiations**.
- **Trình duyệt thật (`http://127.0.0.1:15173`):** Toàn bộ Industrial Light Theme + màu trạm chuẩn hóa (`INBOUND` xanh dương, `SORTING` xanh lá, `CHARGER` cam vàng + `⚡`, `WAIT` xám) + tuyến RMF Planned nét đứt trọn chặng + `SystemResourcesPanel` SVG `0–100%` kiểm chứng trực quan **0 lỗi console / HTTP**.

---

## 14. Kết quả Nghiệm thu Phase 7.6 — Gazebo GUI Quen thuộc, Kiểm toán Điều hướng & Sửa lỗi Tương tác (2026-12-26)

Chi tiết đầy đủ xem tại [docs/PHASE_7_6_REPORT.md](./PHASE_7_6_REPORT.md) và [docs/GAZEBO_GUI_GUIDE.md](./GAZEBO_GUI_GUIDE.md).

### 14.1. Bộ kiểm thử tự động (`make test`)
- **Kết quả:** **`36 / 36 PASS`** (`26/26` Python pytest bổ sung kiểm thử sampling-beat monotonicity, counter-reset, swept-volume `pedestrian_large_01`, nav-graph policy & familiar GUI config + `10/10` Node TypeScript polyline tests).

### 14.2. Benchmark Headless -> Mở Gazebo GUI Trực tiếp -> Đóng GUI (5 Robot, `warehouse_large`)
- **File bằng chứng:** `benchmarks/results/phase76_headless_vs_gui_bench.json` & ảnh chụp `benchmarks/results/gazebo_gui_familiar_phase76.png`.
- **Kết quả:** Boot `13.6 s`, `TF PASS`, `Pedestrian PASS` (`x=18.000`, `min_rack_clearance = 1.05 m`, `0.45 m/s`); **Pha A Headless**: Host `48.9%`, Proj `40.9%`, RAM `3.01 GB`, `RTF=0.999`; **Pha B GUI Balanced**: Host **`57.7%` avg (`59.2%` peak)**, Proj `51.7%`, GPU `26.8%` (NVIDIA RTX A3000 OpenGL 4.6), VRAM `397 MiB`, RAM `3.43 GB`, **`RTF=1.001`**; **Pha C GUI Closed**: `server_survived = True` (`PIDs 16464, 16467`), Host `44.5%`, Proj `41.3%`, VRAM `104 MiB`, RAM `3.12 GB`, **`RTF=1.001`**; `CPU Trend Audit: PASS` (`105` steady samples, `37.8%–54.8%`, `0` false 0% drops, `0` false >85% spikes).

### 14.3. Trình duyệt thật — Live Map Wheel Zoom & Project CPU Trend (`http://127.0.0.1:15173`)
- **Wheel Zoom:** `scrollY` giữ nguyên `66 -> 66 px` (`0 px` delta) và `30 -> 30 px` (`0 px` delta) trên `<canvas>`; cuộn ngoài `<canvas>` bình thường (`30 -> 66 -> 0 px`); Fit reset đúng; **0 lỗi console / 0 lỗi HTTP**.
- **Project CPU Trend:** Hiển thị rõ `SIM LIVE` / `SIM STOPPED`, không còn tụt giả `0%` hay spike giả `100%` (`37.3%–64.3%`).

### 14.4. Nghiệm thu Cuối 10 Đơn hàng E2E (`benchmarks/results/phase76_10task_uat.json`)
- **Kết quả đo thực tế:** **`10 / 10`** mã đơn duy nhất (`P75-01..P75-10`) hoàn thành (`100.0%`), `final_pending_tasks = 0`, `final_active_tasks = 0`, **`RTF = 1.000`** (`895.0 s / 894.9 s`), **`0` va chạm Center/OBB** (`min_obb_clearance = 0.104 m`), `0` deadlock / no-progress / livelock, `0` vi phạm invariant, `0` `UNKNOWN` IDLE, **`8/8` trạm sạc `AVAILABLE`**, `1,484/1,484` route checks PASS, **`project_ram_peak_gb = 3.3 GB`** phẳng suốt 15.5 phút, `steady_proj_cpu = 35.7%–46.3%` (`0` tụt giả / `0` spike giả).
- **Giải trình trung thực JSON gốc:** `verdict: FAIL` trong JSON thô phát sinh duy nhất từ `nav_detour_count = 2` của bộ lọc cảnh báo sơ khởi; kiểm toán log `benchmarks/logs/phase76_uat.log` chứng minh cả 2 đều là cảnh báo giả (`robot_01` rời `INBOUND_1` và `robot_02` vào đúng `INBOUND_2` của `TASK-0007`), **số lần đi vòng sai trạm thực tế = `0`**. Đã tinh chỉnh điều kiện lọc trong `fleet_adapter_node.py` (không sửa JSON gốc).

---

## 15. Kết quả Nghiệm thu Phase 7.7 — AMR Autonomy, Traffic Coordination & Route Integrity (2026-12-26)

Chi tiết đầy đủ xem tại [docs/PHASE_7_7_REPORT.md](./PHASE_7_7_REPORT.md).

### 15.1. Bộ kiểm thử tự động (`make test`)
- **Kết quả:** **`38 / 38 PASS`** (`28/28` Python pytest gồm 2 suite mới kiểm thử toàn vẹn tuyến nguyên tử / cắt prefix / khử hairpin / đổi tuyến quanh làn chặn / OBB cho `INBOUND`/`SORTING` / phân công đa yếu tố vs AGV + `10/10` Node TypeScript polyline tests).

### 15.2. 6 Kịch bản Chứng minh Năng lực AMR (`benchmarks/results/phase77_scenarios.json`)
- **Tổng kết:** **`PASS (6 / 6)`** trên 5 robot Gazebo full physics (`warehouse_large`, `seed=42`):
  - `S1_INTERSECTION_CONFLICT`: **`PASS`** (`165.1 s`, `2/2` đơn + cắt ngang, 7 native RMF mutex, 3 negotiations, `0` va chạm Center/OBB, `min_obb_clearance = 0.225 m`, `0` lỗi route).
  - `S2_UNEXPECTED_OBSTACLE`: **`PASS`** (`170.7 s`, thùng vật lý unmapped spawn trực tiếp trong Gazebo, phản ứng thuần LiDAR + Nav2, `min_dist = 1.446 m`, `0` va chạm).
  - `S3_BLOCKED_AISLE_GLOBAL_REROUTE`: **`PASS`** (`161.6 s`, rào chắn `2.40 m` chặn kín `Wide Aisle 1`, tự phát hiện LiDAR+Nav2 -> `limit_lane_speeds` Open-RMF -> vòng qua hành lang song song `x=10.47–10.54 m` tới `CHARGER_5`, `0` lỗi route).
  - `S4_INTELLIGENT_TASK_ALLOCATION`: **`PASS`** (`172.5 s`, `3/3` đơn, bảo vệ robot pin biên `robot_01` `26%`).
  - `S5_CHARGING_CONTENTION`: **`PASS`** (`434.5 s`, 3 trạm sạc riêng biệt, `0` double-booking, sạc tự nhiên `21% → 95%`, nhả trạm sau footprint `>= 0.25 m`, `8/8` `AVAILABLE`).
  - `S6_ROBOT_FAILURE_RECOVERY`: **`PASS`** (`168.3 s`, tiêm `FAULT` lên `robot_05`, bảo vệ làn/vùng, tái phân công an toàn sang `robot_02`, `parcel_record_count = 1`, `COMPLETED`).

### 15.3. Benchmark Công bằng AMR Intelligent vs AGV Baseline (`benchmarks/results/phase77_amr_vs_agv_bench.json`)
- Cùng 5 robot Gazebo, `warehouse_large`, `seed=42`, 6 đơn + rào chắn `Wide Aisle 1`, cửa sổ `260 s`:
  - **AMR Intelligent** cắt **`-61.61 m` (`-13.7%`)** tổng quãng đường (`386.83` vs `448.44 m`), cắt **`-41.11 m` (`-16.0%`)** quãng đường chạy rỗng (`216.19` vs `257.30 m`, deadhead `55.9%` vs `57.4%`), giảm **`-37.5%`** số lần replan (`20` vs `32`), tự phát hiện rào chắn sau `25 s` (`0` va chạm, `0` lỗi route, `RTF=0.998`).
  - **Ghi nhận trung thực:** Trong cửa sổ `260 s`, AGV hoàn thành `5/6` đơn vs AMR `4/6` do tại `t=140 s` người đi bộ động đứng nhường `5.0 s` trước `robot_03` tại `I_X2_W1` kích hoạt thêm 1 lần tránh làn trên `Express Ave 2` (đã phân tích tại `docs/PHASE_7_7_REPORT.md` & `KNOWN_LIMITATIONS.md`).

### 15.4. Nghiệm thu Cuối 10 Đơn hàng E2E (`benchmarks/results/phase77_10task_uat.json`)
- **Kết quả:** **`verdict: "PASS"`** — **`10 / 10`** mã đơn duy nhất (`P77-01..P77-10`) hoàn thành trong **`702.3 s`** (`RTF = 1.000`, phân bổ đều cả 5 robot `2/3/2/2/1`), `pending = 0`, `active = 0`, **`0` va chạm Center/OBB** (`min_obb_clearance = 0.235 m`, tăng `+126%` so với Phase 7.6), `0` deadlock / no-progress / livelock / nav_detour, **`18` native RMF mutexes**, `184` itineraries, `2/2` negotiations, **`1,149 / 1,149` kiểm tra toàn vẹn tuyến `0` lỗi**, `0` vi phạm tài nguyên, `8/8` trạm sạc `AVAILABLE`, `Host CPU 41.1%`, `Project CPU 38.8%` (`0` false drop/spike), **`project_ram_peak_gb = 2.83 GB`**, kiểm chứng trình duyệt Dashboard **0 lỗi console / HTTP**.


---

## Cập nhật Phase 7.8 — Hybrid Corridor-Based Autonomous Multi-Robot Navigation (2026-12-26)

Chi tiết đầy đủ xem [docs/PHASE_7_8_REPORT.md](./PHASE_7_8_REPORT.md).

- **Unit tests (`make test`):** **`40 / 40 PASS`** (`30` Python pytest + `10` TypeScript polyline projection tests).
- **Controller Benchmark (`phase78_controller_bench.json` — 5 robot Gazebo, 4 đơn):** Cả 3 bộ điều khiển (`RPP`, `DWB`, `MPPI`) đạt **`4/4 PASS`**, `0` va chạm, `RTF=0.998–0.999`; chọn **`DWB`** làm mặc định (`avg=142.11 s`, `0.569 m/s`, `5` unnecessary stops vs `23` RPP, `min_obb_clearance=0.150 m` vs `0.015 m` MPPI).
- **7 Kịch bản Tập trung S1–S7 (`phase78_scenarios.json`):** **`7 / 7 PASS`**, `0` va chạm (S1 Continuous Nav `2` goals/`0` stops/`0.618 m/s`; S2 Wide Corridor Head-on Passing `1.542 m`; S3 Non-Conflicting Intersection `1.094 m`; S4 Narrow `1.4 m` Mutex `large_narrow_aisle`; S5 `TEMPORARY_OBSTACLE -> CLEARING -> CLEAR` auto-reopen vs permanent `OPERATOR_BLOCK`; S6 Coordinated Global Reroute; S7 Charging & Fault Regression).
- **So sánh Công bằng Phase 7.7 vs Phase 7.8 (`phase78_vs_77_bench.json` — cùng 6/6 đơn):** Cả hai **`PASS (6/6)`**, `0` va chạm, `0` deadlock. Phase 7.8 đạt makespan **`241.8 s` vs `336.3 s` (`-28.1%`)**, throughput **`89.3` vs `64.2 tasks/hr` (`+39.1%`)**, avg task **`158.99 s` vs `224.29 s` (`-29.1%`)**, unnecessary stops **`7` vs `32` (`-78.1%`)**, Nav2 goals **`37` vs `205` (`-82.0%`)**, `min_obb_clearance = 0.433 m`, `Proj CPU 41.4%`, `RAM 2777.2 MB`, `RTF = 0.999`.
- **10-Task E2E UAT (`phase78_10task_uat.json`):** **`10/10`** hoàn thành trong `320.2 s` (`112.4 tasks/hr`, cân bằng `2/2/2/2/2`, `pending=0`, `active=0`, `39` goals, `4` stops, `0` deadlocks/detours, `RTF=1.001`), xếp **`PARTIAL`** trung thực do `1` sự kiện AMCL/OBB overlap (`-0.206 m`); đã bổ sung hậu UAT bộ lọc mutex `uint64(-1)` + Cooperative AMCL Proximity Yield (`< 0.85 m`) và vượt `40/40` unit tests.
- **Live Browser Audit (`http://127.0.0.1:15173`):** Light Theme `0` lỗi JS console, đúng 2 toggle tuyến đường (`RMF Planned` ON, `Nav2 Path` OFF, không có Actual Trail), toggle **`Corridors`** debug overlay OFF mặc định & hiển thị đúng polygon/hướng làn/holding points khi bật, wheel zoom `scrollY = 0 px`.

---

## 16. Kết quả Nghiệm thu Phase 7.8.1 — Autonomous Graph-Based Navigation, Precision Docking & Manual Testing (2026-12-27)

Chi tiết đầy đủ xem [docs/PHASE_7_8_1_REPORT.md](./PHASE_7_8_1_REPORT.md) và [docs/MANUAL_TEST_GUIDE.md](./MANUAL_TEST_GUIDE.md).

- **Unit & Frontend Tests (`make test`):** **`46 / 46 PASS`** (`36/36` Python pytest gồm 6 test mới `tests/test_phase781_autonomy_docking.py` kiểm thử 34-station docking specs, `PrecisionDockingController` FSM/re-approach/retry bound, sensor-verified corridor reopening & asymmetric speed governor + `10/10` TypeScript `pathProjection.test.ts`).
- **Per-Robot C++ Global Planner Plugin (`ros2 plugin list`):** `amr_navigation::CorridorGraphPlanner [base: nav2_core::GlobalPlanner]` chạy nội bộ trong `/<ns>/planner_server` của cả 5 robot.
- **Bộ kịch bản tập trung S1–S7 + D3/D8 (`benchmarks/results/phase781_scenarios_s1_s7.json`):** **`PASS (8 / 8)`** trên 5 robot Gazebo full physics:
  - `S1_autonomous_graph_planning`: **`PASS`** (`2` goals cho đơn 2 chặng, `56` mẫu Nav2 path, `max_off_graph=0.574m`, **`0` rack violations**).
  - `S2_continuous_tracking_and_docking`: **`PASS`** (`0` unnecessary stops, đủ `[ALIGNING, DOCKING, DOCKED, UNDOCKING]`, `INBOUND_2` `0.0515m / 0.06°`, `SORTING_G` `0.0526m / 0.03°`).
  - `D3_bad_yaw_live_recovery`: **`PASS`** (xoay lệch `56.4°` -> tự phục hồi về `1.65°`, `pos_err=0.0321m`).
  - `D8_obstructed_docking_bay_guard`: **`PASS`** (thùng vật lý trong `INBOUND_1` -> LiDAR sau phát hiện `0.45m`, chặn false pickup, chuyển `DOCKING_FAILED` sau 2 lần thử).
  - `S3_S6_wide_passing_and_intersections`: **`PASS`** (`4/4` đơn, `wide_simultaneous=True`, `0` collisions, `min_obb=0.476m`, `14/14` dockings verified, `max_yaw=1.55°`).
  - `S4_narrow_corridor_coordination`: **`PASS`** (`2/2` đơn, `0` collisions, `0` deadlocks).
  - `S5_physical_obstacle_sensor_reopen`: **`PASS`** (rào chắn vật lý tại `(13.8, 9.0)` -> LiDAR thực `0.53m` -> reroute hoàn thành `SORTING_C` -> giữ `CLEARING` quá TTL `25s` không tự mở mù -> gỡ rào chắn -> `robot_03` xác nhận trống bằng chùm tia LiDAR hẹp `±4°` -> mở lại `CLEAR`).
  - `S7_charging_precision_docking`: **`PASS`** (`robot_01@CHARGER_7` `0.0538m / 0.05°` và `robot_03@CHARGER_8` `0.044m / 0.07°` đồng thời, `0` double-booking).
- **Nghiệm thu Cuối S8 — 5 Robot, 10 Đơn E2E (`benchmarks/results/phase781_10task_uat.json`):** **`verdict: "PASS"`** — **`10 / 10`** (`TASK-0001..TASK-0010`, `seed=781`, `pending=0, active=0`, `3/2/3/1/1`, `makespan=748.1s`, `avg=171.2s`, `33` goals, `3` stops, `841.29m`), **`CorridorGraphPlanner`** (`596` mẫu Nav2 path, `max_off_graph=0.63m`, **`0` rack violations**), **`28/28` dockings (`20/20` work ops) `100%` verified** (`mean_pos=0.0531m`, `max_pos=0.0766m`, `mean_yaw=0.21°`, `max_yaw=0.97°`), **`0` collisions**, **`min_obb_clearance = +0.091 m`** (0 OBB overlap), `0` deadlocks/livelocks/detours, `387` RMF itineraries, `4` negotiations, **`RTF = 0.998`**, `Host CPU 54.1%`, `Proj CPU 46.4%` (`63.4%` peak).
- **Live Browser Visual Audit (`http://127.0.0.1:15173`, `docs/assets/dashboard_phase781_graph_nav.png`):** **`PASS`** (`0` console errors; 5 đường Nav2 Path bám thẳng trục hành lang bo góc mượt 0 cắt chéo; 2 toggle tuyến chuẩn; mũi tên hướng trạm trong `Corridors` overlay; `Testing Tools` gập mặc định với `+1/+3/+5/+10`; Inspector hiện `CorridorGraphPlanner` & `Docking State (Δp, Δψ)`; wheel zoom `scrollY = 0`).

---

## 17. Kết quả kiểm thử Phase 7.8.2 — Straight Reverse Docking, Direct Task Continuation, Bidirectional Network (3C/5W), Coherent Global Plan & MPPI Active Avoidance

- **Baseline:** Phase 7.8.1 (`29b1841`, tag `phase-7.8.1-baseline`)
- **Báo cáo chi tiết:** `docs/PHASE_7_8_2_REPORT.md`
- **Dữ liệu JSON gốc:** `benchmarks/results/phase782_validation.json`
- **Automated Unit Tests (`make test`):** **`48 / 48 PASS`** (`38` Python pytest + `10` TypeScript tests) — cập nhật fixtures 22 trạm (3 Charger / 5 Wait), bổ sung test cho Straight Reverse Docking (`|cross|`/`|yaw|` & abort-pullout) và mạng đường 2 chiều 4 hành lang bao.
- **Focused Incremental Tests (`scripts/run_phase782_validation.py`):**
  - **Test C — Bidirectional Graph & 3C/5W (`PASS`):** `22` trạm (`6` Inbound, `8` Sorting, `3` Chargers `CHARGER_1..3`, `5` Waiting Bays `WAIT_1..5`), `462/462` cặp trạm thông suốt, `INBOUND_2->WAIT_1=11.30 m`, `WAIT_5->SORTING_A=5.90 m`, `CHARGER_1->INBOUND_6=9.30 m`.
  - **Test A — Straight Reverse Docking (`PASS`):** Từ trạng thái lệch ban đầu (`+0.24 m`, `+25.8°`), `50` mẫu quỹ đạo lùi thực tế trong Gazebo đạt **`max_reverse_cross_track = 0.021 m`**, **`max_reverse_yaw_err = 1.32°`**, kết thúc `pos_err = 0.044 m`, `yaw_err = 2.41°` trong `22.7 s` (không lùi chéo).
  - **Test B — Direct Task Continuation (`PASS`):** 2 đơn nối tiếp `TASK-0001` (`INBOUND_1 -> SORTING_A`) và `TASK-0002` (`INBOUND_2 -> SORTING_B`) hoàn thành trong `303.9 s`, **`went_to_wait_between = False`** (`SORTING_A -> ASSIGNED:INBOUND_2 -> PICKING_UP -> IN_TRANSIT:SORTING_B`).
  - **Test D — Active Local Obstacle Avoidance với MPPI (`PARTIAL` — né vật cản thật đạt, kịch bản cần chú thích):** `robot_04` tự bẻ lái né thùng hàng `0.42 × 0.42 m` lệch **`1.123 m`** (`min_obs_dist = 0.805 m`, `0` va chạm) và tới đích `CHARGER_2` trong `76.8 s` (run trước đó trên `WIDE_AISLE_2` lệch `1.151 m` và nhập lại làn gốc `passed=True, rejoined=True, min_obs_dist=0.849 m`). Raw JSON ghi `FAIL` do robot đổi sang hành lang song song sau khi né thay vì quay lại làn cũ.
  - **Test E — Coherent Global Plan (`PARTIAL` — giảm 94% nhảy tuyến):** `distinct_plan_versions` giảm **`-94%`** (`134 -> 8` trong `433` mẫu nav, `~2.0/leg`), `rmf_replan_delta = 5`; `strategic_aligned_ratio = 0.721` (khi hành lang không bị chặn vì `robot_04` dừng trong Test B, tỉ lệ đo được `1.000`).
- **E2E 5-Robot, 5-Task Clean UAT (`MPPI + CorridorGraphPlanner + 3C/5W`):** **`PASS`**
  - `5/5` đơn hoàn thành trong **`209.2 s`** (**`86.0 tasks/hr`**), `pending = 0`, `active = 0`, `345.88 m` (`69.2 m/task`, giảm `-17.8%` so với Phase 7.8.1).
  - **`10/10` work dockings verified:** `max_pos = 0.0703 m`, `max_yaw = 3.15°`, **`max_rev_cross = 0.0713 m`**, **`max_rev_yaw = 4.07°`** (không còn lùi chéo).
  - **`0` va chạm**, **`min_obb_clearance = +0.200 m`**, **`0` deadlock**, **`0` unnecessary stops**, `16` Nav2 goals, `Host CPU 43.4%`, `Project CPU 42.1%`, **`RTF = 0.996`**.
- **Live Browser Visual Audit (`http://127.0.0.1:15173`, `docs/assets/dashboard_phase782_mppi_3c5w.png`):** **`PASS`** (`0` console errors; `Nav2 Path` mặc định ON, `RMF Planned` mặc định OFF và bật/tắt mượt cho debug; không có `Actual Trail`; xác nhận đúng `3` trạm sạc và `5` ô chờ trên Live Map & Charging Management).

---

## 18. Kết quả kiểm thử Phase 7.9 — Simplified Nav2-Native Multi-Robot System (`NavFn A* + MPPI`, ZERO RMF)

- **Baseline:** Phase 7.8.2 (`0295211`, tag `phase-7.8.2-baseline`, branch `phase-7.8.2-rmf-archive`)
- **Báo cáo chi tiết:** `docs/PHASE_7_9_REPORT.md`
- **Dữ liệu JSON gốc:** `benchmarks/results/phase79_validation.json`
- **Automated Unit Tests (`make test`):** **`49 / 49 PASS`** (`39` Python pytest + `10` TypeScript tests) — bổ sung `test_phase79_balanced_3c5w_rows_and_nav2_native_defaults`.
- **Live Gazebo Validation Suite (`scripts/run_phase79_validation.py` — `5/5 PASS`):**
  - **Test A — Native Nav2 (`PASS`):** `rmf_nodes = 0`, `rmf_topics = 0`, `NavfnPlanner` + `MPPIController` xác nhận qua `ros2 param get`, `robot_01` tới `CHARGER_1` trong `62.4 s` (`118` mẫu `/plan`).
  - **Test B — Active Obstacle Avoidance (`PASS`):** Thùng hàng vật lý `0.42×0.42 m` tại `(25.5, 11.8)` -> `robot_04` bẻ lái né lệch `0.743 m` (`min_obs_dist = 0.724 m`, `0` va chạm) tới `CHARGER_3` trong `60.6 s`.
  - **Test C — Multi-Robot Conflict (`PASS`):** `robot_02` & `robot_05` giao cắt tâm kho đồng thời -> cả 2 tới đích trong `88.6 s`, `0` va chạm, `0` deadlock, `min_pair_dist = 0.459 m`, `min_obb = +0.002 m`.
  - **Test D — RMF-Free Task, Charging, Docking & Direct Continuation (`PASS`):** `robot_05 -> CHARGER_3` & `robot_02 -> CHARGER_1` (2 trạm độc lập, sạc verified); `robot_03` hoàn thành `TASK-0003` & `TASK-0004` trong `312.1 s`, **`went_to_wait_between = False`**, `4/4` dockings verified (`max_rev_cross = 0.047 m`, `max_rev_yaw = 3.50°`), `574` mẫu MPPI `optimal_trajectory`.
  - **Test E — Final E2E 5-Robot, 5-Task Integration (`PASS`):** **`5/5` trong `174.7 s`** (**`103.0 tasks/hr`**, `-16.5%` makespan so với Phase 7.8.2), `pending=0`, `active=0`, `rmf_adapter_active=False`, `314.27 m` (`62.9 m/task`), `14` goals, `0` unnecessary stops, **`10/10` work dockings verified** (`max_pos = 0.073 m`, `max_yaw = 2.15°`, `max_rev_cross = 0.114 m`, `max_rev_yaw = 5.57°`), **`0` va chạm**, **`0` deadlock**, **`min_obb_clearance = +1.307 m`**, `Host CPU 42.6%`, **`Project CPU 38.3%`**, **`Project RAM 2.63 GiB`**, **`RTF = 0.999`**.
- **Auto-Stop Cleanup Verification:** **`post_cleanup_sim_processes = 0`** bên trong `warehouse_amr_ros` sau `make stop-sim`.
- **Live Browser Visual Audit (`http://127.0.0.1:15173`, `docs/assets/dashboard_phase79_nav2_native.png`):** **`PASS`** (`0` console errors, `0` failed HTTP requests, bỏ hoàn toàn RMF toggles/legends/KPIs, giữ **Global Path** ON mặc định + **Local Trajectory** MPPI OFF mặc định, 3 Chargers & 5 Waiting Bays thẳng hàng cân đối, wheel zoom `0 px` scroll).
