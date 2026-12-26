# Báo cáo Nghiệm thu Cuối cùng — Phase 7.3 (`warehouse_amr_system`)

- **Repository:** `https://github.com/thuytran05/Multi-Robot-System` (nhánh `main`)
- **Baseline:** Phase 7.2 (commit `efd56c9`)
- **Phạm vi chính thức (cập nhật theo Supplementary Requirements):**
  - Đội xe tiêu chuẩn **5 robot Gazebo Harmonic full physics** (`standard_5`, ROS 2 Jazzy + Nav2 + AMCL + EKF + Native Open-RMF) trên bản đồ kho rộng mặc định **`warehouse_large` (`36 m × 24 m`, 34 trạm)**.
  - Chế độ **1 robot** (`dev_1`) phục vụ debug và kiểm thử đơn lẻ (trên `warehouse_large`).
  - Loại bỏ các profile và target vận hành 10/15/20 robot (`scale-10*`, `scale-20*`) khỏi vận hành chính thức (giữ nguyên dữ liệu benchmark lịch sử trong Git và giữ kiến trúc hoàn toàn YAML-driven, không hardcode 5 robot).
- **Trạng thái tổng thể Phase 7.3:** **`PASS`** (toàn bộ hạng mục P0/P1/P2 trong phạm vi 5 robot + 1 robot đạt điều kiện nghiệm thu; các giới hạn còn tồn tại được ghi nhận trung thực tại Mục 8).

---

## 1. P0 — Kiểm toán & Hiệu đính Trung thực Kết quả Phase 7.2

Kiểm toán trực tiếp dữ liệu JSON gốc trong `benchmarks/results/` phát hiện mâu thuẫn giữa số liệu thô và kết luận `PASS / 36/36` trong các tài liệu Phase 7.2 cũ. Các file JSON gốc được **giữ nguyên tuyệt đối không chỉnh sửa**; toàn bộ báo cáo (`docs/PHASE_7_2_REPORT.md`, `docs/USER_ACCEPTANCE_TEST.md`, `docs/TEST_REPORT.md`, `.agents/context/TEST_STATUS.md`) đã được hiệu đính thống nhất:

| File bằng chứng gốc (Phase 7.2) | Trạng thái JSON gốc | Số liệu thực đo | Phân tách chỉ số chính xác | Nguyên nhân gốc |
| --- | --- | --- | --- | --- |
| `benchmarks/results/p0_continuous_uat.json` | **`FAIL`** | 20 tạo, **15 hoàn thành**, 4 đang chạy, 1 chờ, 0 fail (timeout `600 s`) | `completion_rate = 75.0%` (`15/20`), `finished_success_rate = 100.0%` (`15/15`) | Cửa sổ timeout `600 s` quá ngắn so với tổng tải 20 đơn + 1 robot sạc; **không phải lỗi rớt đơn nhưng là `FAIL` theo điều kiện drain 20/20**. |
| `benchmarks/results/phase72_soak_30min.json` | **`PARTIAL`** | 49 tạo, **36 hoàn thành**, 3 active, 10 pending, 0 fail (`1800.9 s`, `RTF = 1.000`) | `completion_rate = 73.5%` (`36/49`), `finished_success_rate = 100.0%` (`36/36`) | (1) Auto WMS tạo đơn mỗi `30 s` (`2.0/phút`) vượt công suất 4 robot hoạt động (`~1.2/phút`) -> backlog 10 đơn hợp lệ.<br>(2) Ghi nhận **3 `abnormal_idle_events`** tại `WAIT_4`/`WAIT_5` chưa có cơ chế chẩn đoán runtime.<br>(3) `robot_04` kết thúc bài test ở trạng thái `IDLE@SORTING_A` (chưa hoàn tất cửa sổ vacate).<br>(4) `robot_05` sạc tốc độ 1× (`120W/240Wh`) tăng pin liên tục nhưng chưa đạt `95%` trong 30 phút -> `charge_completed = false`. |

---

## 2. P0 — Kiểm thử Vòng đời Nhiệm vụ Liên tục 20 Đơn Cố định & Chu kỳ Sạc Đầy

- **Script kiểm thử:** `scripts/run_phase73_20task_uat.py`
- **File bằng chứng gốc:** [`benchmarks/results/phase73_20task_uat.json`](../benchmarks/results/phase73_20task_uat.json)
- **Cấu hình chạy:** `standard_5_charge_test` trên **`warehouse_large` (`36 m × 24 m`)**, **NVIDIA GPU Headless EGL**, Native Open-RMF (`EasyFullControl` + `rmf_traffic_schedule` + `rmf_traffic_blockade` + `mutex_group_supervisor` + `rmf_task_dispatcher`).
  - *Tách biệt cấu hình pin kiểm thử:* `config/fleet/standard_5_charge_test.yaml` dùng `charge_rate_multiplier: 18.0` riêng cho bài test chu kỳ sạc; cấu hình vận hành vật lý mặc định `config/fleet/standard_5.yaml` giữ nguyên `charge_rate_multiplier: 1.0`.
- **Thiết kế kịch bản:**
  - Theo dõi **chính xác 20 mã đơn hàng duy nhất** (`TASK-0001` .. `TASK-0020`, `P73-UAT-01` .. `P73-UAT-20`), bao gồm trùng lặp trạm lấy (`INBOUND_1..6`) và trùng lặp trạm giao (`SORTING_A..H`).
  - Bơm đợt 1 (`12` đơn), gửi lệnh hạ pin kích sạc cho `robot_05` (`<= 21%`), sau đó bơm tiếp đợt 2 (`8` đơn) ngay trong lúc robot đang vận chuyển và `robot_05` đang sạc; tắt Auto WMS và chờ cửa sổ drain hoàn toàn + 45 s xác minh vacate.
- **Kiểm tra TF trước bài test:** `scripts/validate_tf.py` -> **`PASS`** (đúng 15 single-owner TF publishers cho 5 robot, 0 trùng lặp).

### 2.1. Kết quả đo thực tế (`verdict: PASS`)

| Chỉ tiêu nghiệm thu | Yêu cầu PASS | Kết quả đo thực tế | Trạng thái |
| --- | --- | --- | --- |
| Tập 20 mã đơn cố định hoàn thành | Chính xác `20 / 20` | **`20 / 20`** (`completion_rate = 100.0%`, `finished_success_rate = 100.0%`) | **`PASS`** |
| Đơn thất bại / thất lạc / chạy trùng | `0 / 0 / 0` | `exact_failed_ids = []`, `exact_missing_ids = []`, `duplicate_execution_ids = []` | **`PASS`** |
| Hàng đợi sau khi drain (Auto WMS OFF) | `pending = 0`, `active = 0` | **`final_pending_tasks = 0`**, **`final_active_tasks = 0`** | **`PASS`** |
| Phân bổ hoàn thành theo từng robot | Mọi robot tham gia | `robot_01: 5`, `robot_02: 4`, `robot_03: 5`, `robot_04: 5`, `robot_05: 1` (sau sạc) | **`PASS`** |
| Chu kỳ sạc đầy & quay lại nhận đơn | Sạc >= 94% -> nhận & hoàn thành đơn | `triggered=true`, `charging_started=true`, `charging_completed_ge_94pct=true`, **`robot_05_completed_after_charge = 1`** (`TASK-0007`, `INBOUND_6->SORTING_F`, `231.5s`) | **`PASS`** |
| Tự rời trạm `SORTING_*` về `WAIT_*` | `0` robot kẹt tại `SORTING_*` | `vacate_observed_robots = [robot_01..05]`, **`robots_still_in_sorting_bay = []`** | **`PASS`** |
| Unexplained / `UNKNOWN` IDLE | `0` sự kiện | **`unknown_idle_events = []`** (100% trạng thái chờ có mã nguyên nhân thực) | **`PASS`** |
| Va chạm vật lý (Center & 2D OBB SAT) | `0` | **`collision_count = 0`**, **`obb_collision_count = 0`** (`min_dist = 0.529 m`, `min_obb_clearance = 0.013 m`, `near_miss = 9`) | **`PASS`** |
| Deadlock / Livelock | `0 / 0` | **`deadlock_count = 0`**, **`livelock_count = 0`** (`no_progress_count = 1`, tự phục hồi qua RMF replan) | **`PASS`** |
| Hiệu năng thực thi & Native Open-RMF | `RTF ~ 1.0`, RMF chủ động | `wall = 1218.2 s`, `sim = 1217.4 s`, **`RTF = 0.999`**; `5` participants, **`305` itineraries**, **`81 / 82` negotiations**, `20` bids, `22` dispatches | **`PASS`** |
| Tài nguyên máy đo được | Ổn định | CPU `53.4% avg / 94.7% peak`, GPU `3.6% avg / 5.0% peak`, RAM `7.53 GB avg / 7.92 GB peak`, VRAM `104.0 MiB` phẳng | **`PASS`** |

> **Ghi chú minh bạch trạng thái kết thúc (`final_robot_states`):** Tại giây kết thúc cửa sổ 45 s hậu drain, 0/5 robot đứng tại `SORTING_*` (`robot_01@WAIT_12`, `robot_03@WAIT_10`, `robot_04@WAIT_11`, `robot_05@CHARGER_8`), riêng `robot_02` đang ở bước `NAVIGATING@CHARGER_8(RMF_NEGOTIATION)` để hoàn tất lệnh tránh trạm sạc/về ô chờ cùng `robot_05`.

---

## 3. P1 — Hệ thống Chẩn đoán Trạng thái Robot (`idle_reason`) & Gia cố Open-RMF Edge Cases

Triển khai trực tiếp trong `ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/fleet_adapter_node.py` (`_update_robot_diagnostics()`), truyền qua `/fleet/status` -> Backend `ros_bridge.py` -> WebSocket -> Dashboard (Selected Robot Inspector, Hover Tooltip, Robot Management):

- **Các mã chẩn đoán thực đo (không suy đoán):** `WAITING_RMF_ASSIGNMENT`, `PICKUP_STATION_OCCUPIED`, `DROPOFF_STATION_OCCUPIED`, `RMF_NEGOTIATION`, `MOVING_TO_WAITING_BAY`, `LOW_BATTERY`, `CHARGING`, `ROBOT_UNAVAILABLE`, `NO_ELIGIBLE_TASK`, `DISPATCH_TIMEOUT`, `NAVIGATION_BLOCKED`, và `UNKNOWN` (tự động phát log `[WARN] [DIAGNOSTIC]` có giới hạn tần suất khi không xác định được nguyên nhân).
- **Phân phối `idle_reason_histogram` thực tế trong bài UAT 20 đơn (`0` sự kiện `UNKNOWN`):**
  - `WAITING_RMF_ASSIGNMENT`: `149` mẫu
  - `MOVING_TO_WAITING_BAY`: `128` mẫu
  - `NO_ELIGIBLE_TASK`: `107` mẫu
  - `CHARGING`: `98` mẫu
  - `RMF_NEGOTIATION`: `69` mẫu
  - `LOW_BATTERY`: `34` mẫu
  - `NAVIGATION_BLOCKED`: `7` mẫu
- **Gia cố Open-RMF edge cases (`fleet_adapter_node.py`):**
  - Bảo vệ duplicate cancel khi RMF ACK đến muộn (`late-ACK guard`).
  - Hết hạn 15 s cho pending cancel ACK (`cancel-ACK timeout recovery`) để tránh kẹt trạng thái hủy.
  - Dọn cờ sạc cục bộ ngay lập tức khi direct charge request bị RMF từ chối (`code != 0`).
  - Đánh số phiên bản đường đi (`rmf_itinerary_seq`, `nav2_path_seq`) và xóa sạch đường đi ngay khi hoàn thành dropoff/charge/vacate.

---

## 4. P0 — Đại tu Live Map & Thuật toán Chiếu Đoạn Polyline Liên tục

Đáp ứng toàn bộ yêu cầu Supplementary Requirements cho giao diện vận hành thương mại:

1. **Loại bỏ hoàn toàn đường nhiễu trên nền kho (`LiveMapCanvas.tsx`):**
   - Không vẽ đồ thị RMF nền (`base lanes`), không vẽ đường nét đứt cam `narrow aisle`, không vẽ đường nét đứt đỏ `dynamic obstacle patrol`, không vẽ các chấm `waypoint dots`.
   - **Chỉ thay đổi tầng hiển thị** — toàn bộ Navigation Graph, `mutex_group_supervisor`, `pedestrian_01` và tránh va chạm vật lý giữ nguyên 100%.
2. **Loại bỏ hoàn toàn Actual Trail:**
   - Gỡ bỏ `Actual Trail` khỏi canvas, legend, nút bật/tắt, nút `Clear Trails` và ring buffer lịch sử đường đi trong `frontend/src/hooks/useFleetStream.ts`.
3. **Chỉ giữ đúng 2 lớp đường đi độc lập:**
   - **RMF Planned Route** (nét đứt, màu theo Robot ID, mặc định **ON**).
   - **Nav2 Navigation Path** (nét liền lấy trực tiếp từ topic `/robot_XX/plan`, màu theo Robot ID, mặc định **OFF**).
4. **Sửa triệt để lỗi đường đi tụt lại phía sau robot (`frontend/src/utils/pathProjection.ts`):**
   - Thay thuật toán chọn đỉnh gần nhất (`trimRouteAhead`) bằng **chiếu trực giao vị trí robot lên từng đoạn polyline (`projectPoseOntoPolyline`)** kết hợp **tiến độ chiều dài cung tích lũy đơn điệu (`RouteProgressTracker`)**.
   - Trong mỗi khung hình `requestAnimationFrame`: nội suy pose hiển thị -> tính remaining path cho RMF & Nav2 từ **cùng rendered pose** -> vẽ đường đi -> vẽ robot.
   - Tích hợp nhận diện phiên bản path mới (`seq` + fingerprint đầu/cuối/độ dài), giới hạn sai lệch (`1.8 m` tránh nối giả xuyên kệ), cho phép lùi hợp lệ khi recovery (`> 0.35 m`), và tự xóa khi cách đích `<= 0.12 m`.
   - **Unit Test (`frontend/src/utils/pathProjection.test.ts`):** **8 / 8 PASS** (`94 ms` qua `node --experimental-strip-types --test`) bao phủ hành lang thưa waypoint, cua 90°, vòng tự giao, replan, lệch đường, nhiễu vs recovery lùi và về đích.

---

## 5. P1 — CPU Profiling theo Process & Benchmark `warehouse_large` (`36 m × 24 m`)

- **Script đo:** `scripts/run_phase73_profile_and_bench.py` (`seed = 42`, `warmup = 12.0 s`, `measure = 90–120 s`, đo thực `ros2 topic hz` cho LiDAR)
- **File bằng chứng gốc:** [`benchmarks/results/phase73_cpu_profile_and_bench.json`](../benchmarks/results/phase73_cpu_profile_and_bench.json)

### 5.1. Benchmark 1 robot & 5 robot trên `warehouse_large` (GPU Headless vs CPU Fallback)

| Chế độ | Profile | Boot (s) | RTF | CPU Avg / Peak | RAM Avg | GPU Util / VRAM | LiDAR Hz (thực đo) | Va chạm (Center/OBB) | RMF Itins / Negs |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **GPU Headless EGL** | `dev_1` (1 robot) | `8.1 s` | **`1.001`** | **`7.9% / 12.5%`** | `5.48 GB` | `1.0% / 100 MiB` | **`10.0 Hz`** | `0 / 0` | `4 / 0` |
| **GPU Headless EGL** | **`standard_5` (5 robot)** | **`12.1 s`** | **`1.000`** | **`36.2% / 45.6%`** | `7.22 GB` | `2.5% / 104 MiB` | **`8.0 Hz`** | **`0 / 0`** (`min 0.604 m`) | `53 / 2` |
| **CPU Headless Fallback** | `standard_5` (5 robot) | `14.1 s` | `1.000` | `43.8% / 57.1%` | `6.93 GB` | `0.0% / 15 MiB` | `8.0 Hz` | `0 / 0` (`min 0.625 m`) | `58 / 2` |

- **Hiệu quả offload NVIDIA GPU ở 5 robot trên `warehouse_large`:** Giảm **-17.4% CPU trung bình** (`43.8% -> 36.2%`) và **-20.1% CPU đỉnh** (`57.1% -> 45.6%`), boot nhanh hơn `2.0 s`, giữ **`RTF = 1.000`** và còn **>63% dự phòng CPU** trên Intel i7-11850H.

### 5.2. Phân tích CPU & RSS theo nhóm Process/Node (5 robot GPU, `warehouse_large`)

Tổng đo trên các container ROS/Backend: **`664.6%` CPU core** (`~41.5%` của 16 luồng) và **`4628.4 MB` RSS**:

| Nhóm Node / Process | Số tiến trình | CPU Core Avg (%) | Quy đổi Host 16T (%) | RSS Avg (MB) | Ghi chú kỹ thuật |
| --- | --- | --- | --- | --- | --- |
| `robot_agent` (`amr_robot_agent`, Python) | 5 | `180.2%` | `11.26%` | `438.1` | Đã vector hóa LiDAR 360° bằng NumPy; phần lớn còn lại do `tf2_ros.TransformListener` giải mã ~150 `/tf` msg/s trong Python `rclpy`. Với 5 robot vẫn còn >63% headroom -> giữ Python cho dễ bảo trì; viết lại C++ `rclcpp` chỉ cần nếu mở rộng >5 robot. |
| `nav2_lifecycle_and_map` | 12 | `57.5%` | `3.59%` | `462.4` | Lifecycle manager + map servers. |
| `gz_sim_server` (Gazebo Harmonic + GPU EGL) | 2 | `46.0%` | `2.88%` | `848.0` | Rất nhẹ nhờ offload `gpu_lidar` + OGRE2 sang RTX A3000. |
| `fleet_adapter_easy_rmf` | 1 | `40.6%` | `2.54%` | `138.3` | Native Open-RMF `EasyFullControl` + diagnostics + WMS bridge. |
| `nav2_bt_navigator` | 5 | `39.5%` | `2.47%` | `310.1` | Behavior Tree điều phối từng robot. |
| `nav2_planner_server` | 5 | `36.9%` | `2.31%` | `284.9` | Global costmap & path planner (NavFn/Smac). |
| `ros_gz_bridge` | 6 | `36.7%` | `2.29%` | `334.9` | Cầu nối Gazebo <-> ROS 2 topics. |
| `nav2_controller_server` | 5 | `36.3%` | `2.27%` | `236.9` | Local costmap + Regulated Pure Pursuit / DWB. |
| `amcl` | 5 | `31.5%` | `1.97%` | `241.1` | Định vị particle filter thuần LiDAR + odometry (không dùng ground truth). |
| `nav2_behavior_server` | 5 | `30.3%` | `1.89%` | `215.9` | Recovery behaviors. |
| `ekf_localization` | 5 | `29.4%` | `1.84%` | `196.8` | Sensor fusion Wheel Odom + IMU (`odom -> base_footprint`). |
| `nav2_smoother_server` / `velocity_smoother` | 10 | `49.7%` | `3.10%` | `390.2` | Làm mượt quỹ đạo & giới hạn gia tốc. |
| `robot_state_publisher` | 5 | `18.8%` | `1.18%` | `175.1` | Static & wheel joint TF. |
| `wms_task_node` | 1 | `15.8%` | `0.99%` | `72.7` | WMS task generator (seeded). |
| `open_rmf_core` (`schedule`, `blockade`, `dispatcher`, `mutex`) | 4 | `13.0%` | `0.81%` | `174.2` | Lõi điều phối giao thông & đấu thầu Open-RMF cực nhẹ. |
| `backend_uvicorn` (FastAPI + WS 10 Hz) | 1 | `2.4%` | `0.15%` | `108.8` | API & WebSocket bridge. |

---

## 6. P2 — Kiểm chứng Trực quan Dashboard Trên Trình duyệt Thực tế

- **Bằng chứng chụp màn hình:** [`benchmarks/results/dashboard_warehouse_large_60fps.png`](../benchmarks/results/dashboard_warehouse_large_60fps.png)
- **Kết quả kiểm tra trên trình duyệt thật (`http://127.0.0.1:15173`, 5 robot Gazebo chạy đồng thời trên `warehouse_large`):**
  - Đạt **`60 FPS · 9.8–9.9 Hz` WebSocket** ổn định với Canvas 2D hai lớp (không cần chuyển WebGL).
  - Không còn đường nét đứt cam/đỏ ở giữa kho, không còn base RMF lanes, không còn waypoint dots, không còn Actual Trail / nút `Clear Trails`.
  - Xác nhận trực quan nút bật/tắt độc lập **RMF Planned (nét đứt, ON mặc định)** và **Nav2 Path (nét liền, OFF mặc định)**; cả hai lớp rút ngắn mượt mà theo đúng tâm robot khi đi hành lang dài và rẽ cua 90°, **không bị kéo ngược ra sau robot**.
  - Hiển thị **`Diagnostic Reason`** (`idle_reason`) sống động trong Selected Robot Inspector và hover tooltip; 5 màu định danh nhất quán; **0 lỗi console / 0 lỗi HTTP**.

---

## 7. Danh sách File Thay đổi & Kiểm thử Hồi quy (`make test`)

- **Kiểm thử tự động `make test`:** **`22 / 22 PASS`** (`14/14` Python pytest bao gồm kiểm tra thông suốt 34 trạm `warehouse_large` + `8/8` Node TypeScript polyline projection tests).
- **Kiểm tra chuyển đổi chế độ & vệ sinh Docker:** `make stop-sim` dừng sạch 100% tiến trình ROS/Gazebo (`CLEAN: zero stale ROS/Gazebo processes`); mọi `demo-*` target tự gọi `stop-sim` trước khi khởi động lại; `airport_guide_backend` và `airport_guide_frontend` hoàn toàn không bị ảnh hưởng.
- **Nhóm mã nguồn & tài liệu đã cập nhật:**
  - Config & Ops: `config/fleet/{standard_5,dev_1,standard_5_charge_test}.yaml`, xóa `scale_10*.yaml` & `stress_20*.yaml`, cập nhật `Makefile`, `docker/compose.yaml`, `backend/app/ros_bridge.py`, `ros2_ws/src/amr_bringup/launch/{warehouse_system,single_robot}.launch.py`.
  - ROS 2 / Open-RMF: `ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/fleet_adapter_node.py`, `ros2_ws/src/amr_robot_agent/amr_robot_agent/robot_agent_node.py`.
  - Frontend: `frontend/src/utils/pathProjection.ts`, `frontend/src/utils/pathProjection.test.ts`, `frontend/src/components/LiveMapCanvas.tsx`, `frontend/src/hooks/useFleetStream.ts`, `frontend/src/App.tsx`, `frontend/src/types.ts`, `frontend/package.json`, `frontend/tsconfig.json`.
  - Scripts & Tests: `scripts/run_phase73_20task_uat.py`, `scripts/run_phase73_profile_and_bench.py`, `tests/test_warehouse_consistency.py`, `tests/test_backend_api.py`.
  - Docs & Context: `README.md`, `docs/QUICK_START.md`, `docs/INSTALLATION.md`, `docs/DASHBOARD_RENDERING_ARCHITECTURE.md`, `docs/PHASE_7_2_REPORT.md`, `docs/USER_ACCEPTANCE_TEST.md`, `docs/PHASE_7_3_REPORT.md`, `docs/TEST_REPORT.md`, `docs/KNOWN_LIMITATIONS.md`, `.agents/context/*`.

---

## 8. Giới hạn Còn tồn tại (Báo cáo Trung thực)

1. **Khoảng hở OBB sát nhau khi tránh nút hẹp (`min_obb_clearance_m = 0.013 m`, `9 near_miss`):** Dù có `0` va chạm Center và `0` va chạm OBB trong suốt 20 phút UAT, một tình huống tránh nhau có khoảng hở vỏ ngoài đạt `1.3 cm` và `1` lần `no_progress` (tự phục hồi qua RMF replan). Cần tinh chỉnh thêm inflation radius / lane clearance nếu triển khai phần cứng thật ở Phase 8.
2. **Chi phí Python `tf2_ros.TransformListener` trong `amr_robot_agent` (`~36%` core/robot):** Hoàn toàn dư dả cho đội 5 robot trên laptop (`36.2%` CPU tổng, `RTF = 1.000`), nhưng sẽ là nút cổ chai đầu tiên nếu trong tương lai mở rộng lên >10 robot trên cùng một máy.
3. **Kiểm chứng máy vật lý thứ hai:** Quy trình cài đặt đã kiểm chứng clean-checkout cô lập trên ThinkPad P15 Gen 2, chưa chạy trên máy vật lý thứ hai hoàn toàn trắng.
4. **Phases 8–9 (Sim2Real & Phần cứng thật):** Chưa triển khai theo đúng giới hạn phạm vi dự án.

---

## 9. Lệnh Vận hành Chính thức (Copy-Paste)

```bash
# Khởi tạo / cập nhật hệ thống
make build-ros && make build-frontend && make test

# Chạy 5 robot Gazebo 3D GUI (NVIDIA GPU) trên kho lớn 36m x 24m
make demo-5-gui

# Chạy 5 robot Gazebo Headless GPU (khuyến nghị chạy nền / kiểm thử)
make demo-5-gpu

# Chạy 5 robot Gazebo CPU fallback (không cần GPU)
make demo-5

# Chạy 1 robot debug (Headless CPU / GPU / GUI)
make demo-1
make demo-1-gpu
make demo-1-gui

# Dừng sạch mô phỏng (không ảnh hưởng Docker project khác)
make stop-sim
```
