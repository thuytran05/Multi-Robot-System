# Báo cáo Nghiệm thu Phase 7.9 — Simplified Nav2-Native Multi-Robot System

- **Repository:** `https://github.com/thuytran05/Multi-Robot-System`
- **Baseline:** Phase 7.8.2 (`0295211`, checkpoint tag `phase-7.8.2-baseline` & branch `phase-7.8.2-rmf-archive`)
- **Dữ liệu kiểm chứng gốc:** `benchmarks/results/phase79_validation.json`
- **Bằng chứng Dashboard:** `docs/assets/dashboard_phase79_nav2_native.png`
- **Kết luận tổng thể:** **`PASS` (`49/49` unit tests, `5/5` live Gazebo Tests A–E PASS, Live Browser Audit PASS, tự động dừng mô phỏng `0` tiến trình còn sót)**

---

## 1. Kiến trúc Before / After

| Thành phần | Phase 7.8.2 (Before) | Phase 7.9 (After — Mặc định) |
| --- | --- | --- |
| **Điều phối chiến lược & giao thông** | Native Open-RMF (`rmf_traffic_schedule`, `rmf_traffic_blockade`, `mutex_group_supervisor`, `rmf_task_dispatcher`, `EasyFullControl`) | **Nav2-Native Fleet Manager (`enable_rmf=false`)** — tái sử dụng `TaskEngine` + `StationResourceManager` OBB 2D + điều phối xung đột tối thiểu khi kẹt đối đầu |
| **Global Planner (mỗi robot)** | Custom C++ `CorridorGraphPlanner` + `/fleet/corridor_constraints` + RMF itinerary sync | **Native Nav2 `nav2_navfn_planner::NavfnPlanner` (A\*)** thuần trên static/global costmap — tự do tìm đường ngắn nhất không ràng buộc lane centerline |
| **Local Controller (mỗi robot)** | `nav2_mppi_controller::MPPIController` (DiffDrive) | **Giữ nguyên `MPPIController` (DiffDrive)** + bật `optimal_trajectory` nhẹ (`trajectory_step=50, time_step=10`) phục vụ debug né vật cản |
| **Docking & Undocking** | Straight Reverse Docking (`±4.5°` Stanley micro-trim, abort-pullout) | **Giữ nguyên 100%** (Straight Reverse Docking + pose/yaw verification + straight undocking) |
| **Bố trí trạm 3C / 5W (`36 × 24 m`)** | Charger `x=[7.5, 21.5, 29.5]`; Wait `x=[6.5, 13.8, 21.5, 28.5, 31.0]` | **2 hàng thẳng cân đối đều nhau:** 3 Chargers hàng Bắc `y=22.8, x=[8, 18, 28]` (cách đều `10.0 m`); 5 Waiting Bays hàng Nam `y=1.2, x=[6, 12, 18, 24, 30]` (cách đều `6.0 m`, 5 robot spawn đúng tâm) |
| **Dashboard Live Map** | `Nav2 Path` + `RMF Planned` + `Corridors` + RMF Confirmed/Preview + RMF KPIs | **Đơn giản hóa cho Nav2-Native:** chỉ 1 **Global Path** chính (mặc định ON) + tùy chọn **Local Trajectory** MPPI (mặc định OFF), bỏ toàn bộ RMF toggles/legends/KPIs |
| **Vòng đời mô phỏng sau test** | Cần dừng thủ công sau script | **Bắt buộc tự động `make stop-sim`** trong `try/finally` + signal handler (trừ khi truyền `KEEP_RUNNING=1`) |

> **Khả năng mở rộng tương lai:** Toàn bộ mã nguồn Open-RMF & `CorridorGraphPlanner` vẫn được giữ nguyên (lưu tại nhánh `phase-7.8.2-rmf-archive` và có thể bật lại khi cần bằng `ENABLE_RMF=true PLANNER_TYPE=corridor_graph`), nhưng **không hoạt động trong chế độ mặc định**.

---

## 2. Các dependency RMF đã loại bỏ khỏi runtime mặc định

Trong chế độ mặc định (`ENABLE_RMF=false`, `PLANNER_TYPE=navfn`, `CONTROLLER_TYPE=mppi`, `NAVIGATION_MODE=nav2_native`):
- **0 node Open-RMF khởi chạy** (xác minh trực tiếp bằng `ros2 node list` trong Test A): không có `rmf_traffic_schedule_primary`, `rmf_traffic_blockade`, `rmf_mutex_group_supervisor`, `rmf_task_dispatcher`.
- **0 topic RMF & corridor graph hoạt động** (xác minh bằng `ros2 topic list` trong Test A): không có `/rmf_traffic/*`, `/rmf_task/*`, `/mutex_group_states`, `/fleet/corridor_constraints`, `/<ns>/corridor_plan_meta`.
- `amr_fleet_adapter` không khởi tạo `rmf_adapter.Adapter` hay `EasyFullControl`.

---

## 3. Cơ chế phân công nhiệm vụ & quản lý tài nguyên mới (`_tick_nav2_native`)

- **Phân công trực tiếp (`_dispatch_pending_tasks_nav2_native`):** Tái sử dụng `TaskEngine.select_dispatch_batch()` với khoảng cách trực tiếp, xét ưu tiên đơn (có chống starvation), khoảng cách deadhead, biên độ pin, tải công việc và sức chứa trạm `= 1` bằng 2D OBB (`StationResourceManager`).
- **One Mission Goal per Leg:** Server gửi duy nhất 1 lệnh `navigate_to(x, y, yaw, task_id, dock_station)` cho mỗi chặng (`TO_PICKUP`, `TO_DROPOFF`, `TO_CHARGER`, `VACATE_WAIT`) trực tiếp xuống `amr_robot_agent` -> tự động **Straight Undocking** -> 1 goal `NavigateToPose` (`NavFn A* + MPPI`) tới `approach_pose` -> **Straight Reverse Docking** & kiểm định sai số `(Δp, Δψ)` trước khi nhận/trả hàng hoặc sạc.
- **Direct Task Continuation:** Ngay khi hoàn tất `DROPPING_OFF`, server gọi `_dispatch_pending_tasks_nav2_native()` trên cùng tick (`<1 ms`) -> robot nhận ngay đơn tiếp theo (`SORTING -> UNDOCKING -> NEXT INBOUND`) mà không vòng về `WAIT`.
- **Quản lý trạm sạc & ô chờ thống nhất:** Giữ nguyên toàn bộ `StationResourceManager` 6 trạng thái (`AVAILABLE / RESERVED / OCCUPIED / CHARGING / VACATING / BLOCKED`), OBB hysteresis (`0.15 m / 0.25 m`), hàng đợi sạc ưu tiên chống starvation, và không bao giờ fallback vào ô đang bị chiếm dụng.
- **Giải quyết xung đột tối thiểu (`_resolve_nav2_native_conflicts`):** Không cản trở MPPI né nhau ở hành lang rộng; chỉ can thiệp nếu 2 robot đang di chuyển bị kẹt đối đầu thật sự (`dist < 1.55 m`, cả hai `|v| < 0.05 m/s` trên `2.5 s` -> nhường ưu tiên/replan; trên `6.0 s` -> robot ưu tiên thấp hơn thực hiện `YIELD_RECOVERY` lùi ra vùng trống rồi tự nối lại đích nhiệm vụ).

---

## 4. Kết quả kiểm thử thực nghiệm (Phase 7.9)

### 4.1. Automated Unit Tests (`make test`)
- **`49 / 49 PASS`** (`39` Python pytest + `10` TypeScript tests) — kế thừa các unit test docking/resource/safety và bổ sung `test_phase79_balanced_3c5w_rows_and_nav2_native_defaults`.

### 4.2. Live Gazebo Tests A–E (`benchmarks/results/phase79_validation.json`)

| Bài kiểm thử | Kết quả | Bằng chứng thực đo |
| --- | --- | --- |
| **Test A — Native Nav2** | **`PASS`** | **`rmf_nodes = 0`**, **`rmf_topics = 0`**, `GridBased.plugin = nav2_navfn_planner::NavfnPlanner`, `FollowPath.plugin = nav2_mppi_controller::MPPIController`, `robot_01` đi tới `CHARGER_1 (7.979, 22.759, -1.595)` trong `62.4 s` (`118` mẫu `/plan`) |
| **Test B — Obstacle Avoidance** | **`PASS`** | Thùng hàng vật lý `0.42×0.42 m` không có trong static map tại `(25.5, 11.8)`: `robot_04` chủ động bẻ lái né lệch **`0.743 m`** (`min_obs_dist = 0.724 m`, **`0` va chạm**) và tới `CHARGER_3` trong `60.6 s` |
| **Test C — Multi-Robot Conflict** | **`PASS`** | `robot_02` (`WAIT_2 -> SORTING_G`) và `robot_05` (`WAIT_5 -> INBOUND_5`) giao cắt tâm kho đồng thời: cả 2 tới đích trong `88.6 s`, **`0` va chạm**, **`0` deadlock**, `min_pair_dist = 0.459 m`, `min_obb = +0.002 m` |
| **Test D — RMF-Free Task, Charging, Docking & Direct Continuation** | **`PASS`** | `robot_05 -> CHARGER_3` & `robot_02 -> CHARGER_1` (2 trạm độc lập, sạc verified, 0 trùng lặp); `robot_03` hoàn thành 2 đơn nối tiếp `TASK-0003` & `TASK-0004` trong `312.1 s`, **`went_to_wait_between = False`** (`SORTING_A -> ASSIGNED:INBOUND_2 -> PICKING_UP -> IN_TRANSIT:SORTING_B`), `4/4` dockings verified (**`max_rev_cross = 0.047 m`**, **`max_rev_yaw = 3.50°`**), `574` mẫu MPPI `optimal_trajectory` |
| **Test E — Final E2E 5-Robot, 5-Task Integration** | **`PASS`** | **`5/5` đơn hoàn thành trong `174.7 s`** (**`103.0 tasks/hr`**, nhanh hơn `-16.5%` so với Phase 7.8.2 `209.2 s`), `pending=0`, `active=0`, `rmf_adapter_active=False`, tổng quãng đường **`314.27 m`** (`62.9 m/đơn`), `14` Nav2 goals, **`0` unnecessary stops**, **`10/10` work dockings verified** (`max_pos = 0.073 m`, `max_yaw = 2.15°`, `max_rev_cross = 0.114 m`, `max_rev_yaw = 5.57°`), **`0` va chạm**, **`0` deadlock**, **`min_obb_clearance = +1.307 m`** |

### 4.3. Tài nguyên hệ thống (5 Robot Gazebo GPU Headless — Nav2-Native)

| Chỉ số | Phase 7.8.2 (Open-RMF + CorridorGraph + MPPI) | Phase 7.9 (Pure Nav2-Native: NavFn A\* + MPPI) | Cải thiện |
| --- | --- | --- | --- |
| **Makespan 5 đơn (5 robot)** | `209.2 s` (`86.0 /hr`) | **`174.7 s` (`103.0 /hr`)** | **`-16.5%` thời gian (`+19.8%` thông lượng)** |
| **Tổng quãng đường 5 đơn** | `345.88 m` | **`314.27 m`** | **`-9.1%` quãng đường** |
| **Project CPU trung bình** | `42.1%` | **`38.3%`** | **`-3.8 pp` CPU dự án** |
| **Host CPU trung bình** | `43.4%` | **`42.6%`** | `-0.8 pp` |
| **Tổng Project RAM (`docker stats`)** | `~2.83 GiB` | **`2.63 GiB`** (`ros 2.53 GiB` + `backend 86 MiB` + `frontend 13 MiB`) | **`-0.20 GiB` RAM** |
| **Gazebo RTF trung bình** | `0.996` | **`0.999`** | Ổn định thời gian thực |

### 4.4. Kiểm chứng Dashboard thực tế (`http://127.0.0.1:15173`)
- **Kết quả:** **`PASS`** (`0` JS console errors, `0` failed HTTP requests, wheel zoom `0 px` page scroll).
- Sidebar hiển thị `Nav2-Native · ROS 2 Jazzy`, đã bỏ hoàn toàn nút `RMF Planned`, `Corridors`, `Actual Trail`, legend `RMF Confirmed/Preview`, và các thẻ `RMF Participants / Negotiations`.
- Chỉ hiển thị **Global Path** (ON mặc định, dữ liệu thật từ `/<ns>/plan` + Target marker) và nút **Local Trajectory** (OFF mặc định, hiển thị đường MPPI `/<ns>/optimal_trajectory` đã biến đổi tọa độ `odom -> map`).

![Phase 7.9 Nav2-Native Dashboard](./assets/dashboard_phase79_nav2_native.png)

---

## 5. Xác nhận dừng mô phỏng & Giới hạn còn tồn tại

- **Xác nhận tự động dừng mô phỏng:** Cả `scripts/run_phase79_validation.py` và `scripts/run_phase782_validation.py` đều đã cài `try/finally` + signal handler tự động đóng Gazebo GUI và chạy `make stop-sim`. Sau khi kết thúc kiểm thử, hệ thống đã xác minh **`post_cleanup_sim_processes = 0`** bên trong `warehouse_amr_ros`; các container `airport_guide_backend` và `airport_guide_frontend` hoàn toàn không bị tác động.
- **Giới hạn còn tồn tại:**
  - `project_ram_mb` từ endpoint `/api/resources` trong container backend trả `null` (RAM thực tế được đo trực tiếp qua `docker stats` là `2.63 GiB`).
  - Trong Test C (2 robot giao cắt tự do không dùng lane 1 chiều), khoảng cách tâm tối thiểu đạt `0.459 m` (`min_obb = +0.002 m`, `0` va chạm) do 2 robot đi cắt ngang cùng lúc qua khoảng hở giữa kệ; trong bài E2E 5 đơn thực tế `min_obb_clearance = +1.307 m`.
  - Phần cứng thật (Raspberry Pi + ESP32 + MPU6050, Phase 8–9) chưa triển khai trong phase này; kiến trúc Nav2-Native mới (`NavFn A* + MPPI`) đã tương đồng trực tiếp với stack robot thật.

---

## 6. Lệnh copy-paste để tự chạy thử

```bash
# 1. Khởi chạy 5 robot chế độ Nav2-Native mặc định (NavFn A* + MPPI, ZERO RMF, GPU Headless)
make run

# 2. Kiểm tra trạng thái 5 robot & mở Dashboard tại http://127.0.0.1:15173
make status

# 3. (Tùy chọn) Mở / đóng Gazebo 3D GUI nóng mà không dừng mô phỏng
make gui
make gui-stop

# 4. Chạy bài test thủ công 3 hoặc 5 đơn trên phiên đang chạy (không tự dừng phiên của bạn)
make test-3
make test-5
make test-summary

# 5. Reset sạch phiên mô phỏng hoặc dừng hoàn toàn mô phỏng sau khi test xong
make reset-sim
make stop-sim
```
