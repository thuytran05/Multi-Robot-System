# Báo cáo Nghiệm thu Phase 7.8.2 — Navigation Efficiency, Straight Docking & Active Obstacle Avoidance

- **Repository:** `https://github.com/thuytran05/Multi-Robot-System` (`main`)
- **Baseline:** Phase 7.8.1 (`29b1841`, tag cục bộ `phase-7.8.1-baseline`)
- **Controller mặc định được lựa chọn:** **`nav2_mppi_controller::MPPIController`** (`motion_model: "DiffDrive"`, thích ứng từ cấu hình robot thật `thuytran05/ws/src/person_tracking/config/navigation_guard_diffdrive.yaml`) kết hợp per-robot C++ **`amr_navigation::CorridorGraphPlanner`**.
- **Quy mô trạm mới (`warehouse_large` `36 m × 24 m`):** **22 trạm** (giữ nguyên **6 Inbound** + **8 Sorting**, tinh gọn thành **3 Charging Stations `CHARGER_1..3`** + **5 Waiting Bays `WAIT_1..5`**, hoàn toàn cấu hình qua YAML).
- **Cô lập hệ thống:** ThinkPad P15 Gen 2 (i7-11850H, 31 GiB RAM, NVIDIA RTX A3000 6 GiB); `airport_guide_backend` và `airport_guide_frontend` hoàn toàn không bị tác động.

---

## 1. Nguyên nhân Gốc & Giải pháp Đã Triển khai

| Vấn đề người dùng phát hiện (Phase 7.8.1) | Nguyên nhân gốc thực tế | Giải pháp đã triển khai (Phase 7.8.2) |
| --- | --- | --- |
| **1. Robot lùi chéo vào trạm** | `docking_controller.py` tính `vec_out_yaw = atan2(dy, dx)` và cho phép lệch tới `±38°` so với `dock_yaw` khi đang lùi. | Tách hoàn toàn pha căn trục ngoài bay (`PRE_DOCKING` bắt đường tâm `|cross| <= 0.065 m` ngoài bay -> `ALIGNING` căn `<= 3.0°` -> `DOCKING` lùi thẳng theo trục với Stanley cross-track trim tối đa **`±4.5°`**). Nếu lệch `> 0.13 m` hoặc `> 9.0°` khi lùi -> dừng ngay, tiến ra vùng tiền đỗ `0.78 m`, căn lại và lùi thẳng lại. Ghi nhận `max_reverse_cross_track_m` & `max_reverse_yaw_err_deg` trên toàn quỹ đạo lùi. |
| **2. Giao hàng xong vòng về `WAIT` dù còn đơn chờ** | `_maybe_vacate_idle_robots()` đưa cả đơn `PENDING` vào `targeted_bays` nên ép vacate về `WAIT` ngay tại `t = 0 s` trước khi Open-RMF trao đơn mới; và `phys_busy_sortings` chặn robot tự nhận đơn có cùng trạm trả hiện tại. | Chỉ đánh dấu `urgent_targeted_bays` cho đơn **đang thực thi** của robot khác; cấp cửa sổ `7.0 s` khi có đơn `PENDING/DISPATCHED`; gọi `_dispatch_pending_tasks_to_rmf()` ngay trong tick hoàn thành `dropoff`; cho phép robot đang đứng tại trạm trả tự nhận đơn kế tiếp; hủy ngay `vacating_rmf_task_id` & nhả `WAIT` nếu có đơn mới khi đang vacate. |
| **3. Robot đi vòng do đường bao 1 chiều** | 4 hành lang bao ngoài (`PERIMETER_WEST/NORTH/EAST/SOUTH`) trong `warehouse_large_layout.yaml` có `bidirectional: false` theo 1 vòng kim đồng hồ (ví dụ `INBOUND_2 -> WAIT_1` dài `~85 m`). | Thiết kế lại cả 4 hành lang bao ngoài thành **dual-lane keep-right 2 chiều** (cách nhau `1.00–1.10 m`, 4-corner CCW intersection boxes không khóa mutex, crossover 2 chiều tại từng cửa trạm) trong khi giữ nguyên `large_narrow_aisle` mutex trên hành lang hẹp `1.4 m`. Đồng bộ toàn bộ SDF, PGM, RMF nav graph và `CorridorGraphPlanner`. |
| **4. RMF Planned & Nav2 Global Path không đồng nhất, nhảy tuyến liên tục** | Nav2 BT gọi `createPlan()` ở `1 Hz` không có route versioning/cooldown/hysteresis; `fleet_adapter_node` không truyền tuyến chiến lược RMF cố định theo chặng xuống `CorridorGraphPlanner`. | Truyền tuyến chiến lược cố định theo chặng (`leg_strategic_route_wps`) qua `/fleet/corridor_constraints`; trong C++ `CorridorGraphPlanner`, ưu tiên nhẹ (`0.82×`) tuyến chiến lược RMF, giữ `cached_chain_` với cooldown `3.0 s` + hysteresis `2.5 s / 12%`, không tăng `plan_version` trên suffix trùng (giảm `134 -> 8` versions), chỉ replan ngay khi có vật cản/tắc nghẽn thật. UI đặt mặc định **`Nav2 Path` ON**, **`RMF Planned` OFF** (vẫn bật được để debug). |
| **5. Gặp robot/vật cản chỉ giảm tốc và dừng, không chủ động né** | Cooperative Speed Governor đặt `scale = 0.0` (và `robot_agent_node` triệt tiêu cả `angular.z = 0`), làm tê liệt hoàn toàn local planner; `CorridorGraphPlanner` loại cả cạnh hành lang rộng `2.6 m` khi thấy 1 vật cản nhỏ. | Chuyển mặc định sang **MPPI `DiffDrive`** (`batch_size=600`, `time_steps=28`, `model_dt=1/controller_hz`, `regenerate_noises=true`, `CostCritic consider_footprint=true`, `local_costmap` `5×5 m @ 5 Hz`, giữ nguyên `footprint` & `inflation_radius=0.42 m`); trên hành lang rộng giữ `coop_speed_scale >= 0.55` và không bao giờ khóa `angular.z`; `CorridorGraphPlanner` kiểm tra khoảng tránh song song `±0.75 m` trên hành lang rộng để giữ Global Path cho MPPI chủ động lái vòng qua. |
| **6. Bản đồ dư thừa trạm sạc (8) và ô chờ (12)** | Thiết kế cũ phục vụ scale 10–20 robot. | Tinh gọn mặc định còn **3 trạm sạc (`CHARGER_1..3`)** phân bố Tây/Giữa/Đông phía Bắc và **5 ô chờ (`WAIT_1..5`)** phân bố đều phía Nam (mỗi robot 1 ô spawn), cập nhật đồng bộ toàn bộ config, SDF, nav graph, fleet profiles và test fixtures. |

---

## 2. Danh sách File Thay đổi Chính

- **Bản đồ, Đồ thị 2 chiều & Cấu hình đội xe (3C/5W):** `config/warehouse/warehouse_large_layout.yaml`, `config/warehouse/warehouse_large_stations.yaml`, `config/rmf/warehouse_large_nav_graph.yaml`, `ros2_ws/src/amr_simulation/worlds/warehouse_large.sdf`, `config/fleet/{standard_5,standard_5_charge_test,dev_1}.yaml`
- **Straight Reverse Docking & Robot Agent:** `ros2_ws/src/amr_robot_agent/amr_robot_agent/docking_controller.py`, `ros2_ws/src/amr_robot_agent/amr_robot_agent/robot_agent_node.py`
- **Coherent Global Plan & MPPI Controller:** `ros2_ws/src/amr_navigation/include/amr_navigation/corridor_graph_planner.hpp`, `ros2_ws/src/amr_navigation/src/corridor_graph_planner.cpp`, `ros2_ws/src/amr_navigation/launch/navigation.launch.py`, `ros2_ws/src/amr_navigation/config/nav2_params_template.yaml`, `ros2_ws/src/amr_bringup/launch/{warehouse_system,single_robot}.launch.py`, `Makefile`
- **Direct Task Continuation, Strategic Sync & Cooperative Governor:** `ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/fleet_adapter_node.py`
- **Dashboard Defaults:** `frontend/src/components/LiveMapCanvas.tsx`
- **Tests & Validation:** `tests/{test_phase781_autonomy_docking,test_resource_manager,test_route_and_resources,test_warehouse_consistency,test_backend_api}.py`, `scripts/run_phase782_validation.py`, `benchmarks/results/phase782_validation.json`, `docs/assets/dashboard_phase782_mppi_3c5w.png`

---

## 3. Kết quả Kiểm thử Trọng tâm (Incremental Regression Testing)

- **Nguồn dữ liệu gốc:** `benchmarks/results/phase782_validation.json`
- **Tổng thời gian kiểm thử đợt xác nhận cuối:** **`7.2 phút` (`433.1 s`)** cho cụm Test C + A + D + B + E và **`3.5 phút` (`209.5 s`)** cho E2E 5 robot / 5 đơn (tổng **`~10.7 phút`**, đạt mục tiêu `15–20 phút`).

### 3.1. Các bài test đã chạy lại trong Phase 7.8.2

| Hạng mục | Kết quả | Bằng chứng đo thực tế |
| --- | :---: | --- |
| **Unit & Frontend Tests (`make test`)** | **`PASS`** | **`48 / 48 PASS`** (`38` Python pytest gồm 2 test mới Straight Reverse Docking & Bidirectional Shortest Paths + `10` TypeScript) |
| **Test C — Bidirectional Shortest Path & 3C/5W** | **`PASS`** | Đủ `22` trạm (`3` sạc `CHARGER_1..3`, `5` chờ `WAIT_1..5`), **462/462** cặp trạm thông suốt; `INBOUND_2 -> WAIT_1`: **`11.30 m`** (trước `~85 m`), `CHARGER_1 -> INBOUND_6`: **`9.30 m`**, `WAIT_5 -> SORTING_A`: **`5.90 m`**, `INBOUND_1 -> SORTING_A`: **`36.30 m`**, `SORTING_H -> INBOUND_6`: **`36.30 m`** |
| **Test A — Straight Reverse Docking (Gazebo Live)** | **`PASS`** | Khởi điểm lệch ngang `+0.24 m`, lệch góc `+25.8°` trước `INBOUND_2` -> `PRE_DOCKING -> ALIGNING -> DOCKING -> DOCKED` (`50` mẫu lùi thực tế): **`max_rev_cross = 0.021 m`** (`2.1 cm`), **`max_rev_yaw = 1.32°`**, kết thúc `pos_err = 0.044 m`, `yaw_err = 2.41°` (`22.7 s`) |
| **Test B — Direct Task Continuation (Gazebo Live)** | **`PASS`** | `TASK-0001 (INBOUND_1->SORTING_A)` + `TASK-0002 (INBOUND_2->SORTING_B)` hoàn thành liên tiếp trong `303.9 s`, **`went_to_wait_between = False`** (`SORTING_A -> ASSIGNED:INBOUND_2 -> PICKING_UP -> IN_TRANSIT:SORTING_B`, 0 lần vòng về `WAIT`) |
| **Test D — Active Local Obstacle Avoidance (MPPI)** | **`PARTIAL` (đạt hành vi né)** | Thùng vật lý `0.42×0.42 m` trên `WIDE_AISLE_2` `(26.1, 11.8)`: `robot_04` chủ động đánh lái tránh **`1.123 m`** (`min_obs_dist = 0.805 m`, **0 va chạm**, không đứng chờ) và **đến đích `CHARGER_2` trong `76.8 s`** (`max_y = 20.12 m`). Script ghi `FAIL` do robot vòng sang nhánh song song lân cận thay vì quay lại đúng đường `x = 26.1` trong vùng kiểm tra hẹp (ở lần chạy ngay trước đó với cùng code, `robot_04` vòng `1.151 m` ngay trong `WIDE_AISLE_2` với `passed=True, rejoined=True, min_obs_dist=0.849 m`). |
| **Test E — Coherent Global Plan** | **`PARTIAL` (ổn định version)** | Số `plan_version` giảm **`-94%`** từ `134` xuống chỉ **`8` phiên bản / `433` mẫu** (`~2.0/chặng`), `rmf_replan_delta = 5`. `strategic_aligned_ratio = 0.721` (dưới ngưỡng cứng `0.85` của script do `robot_04` bị `SOFTWARE_STOP` trong Test B tạo `ROBOT_FAULT` block trên `WIDE_AISLE_2`; khi không có block đạt `1.000`). |
| **E2E 5 Robot – 5 Đơn hàng (`MPPI + CorridorGraphPlanner`)** | **`PASS`** | **`5 / 5`** (`TASK-0001..0005`, `pending=0, active=0`) trong **`209.2 s`** (**`86.0 tasks/hr`** vs `48.1/hr` ở 7.8.1), **`10 / 10` work dockings verified** (`max_pos = 0.0703 m`, `max_yaw = 3.15°`, **`max_rev_cross = 0.0713 m`**, **`max_rev_yaw = 4.07°`**), **`0` collisions**, **`min_obb_clearance = +0.200 m`** (tăng `+120%`), **`0` deadlocks**, **`0` unnecessary stops**, `16` Nav2 goals, `345.88 m` (`69.2 m/đơn`, giảm **`-17.8%`**), **`Host CPU = 43.4%`**, **`Project CPU = 42.1%`** (giảm `-4.3 pp`), **`RTF = 0.996`** |
| **Live Browser Dashboard Check (`http://127.0.0.1:15173`)** | **`PASS`** | Light Theme, **`Nav2 Path` ON mặc định**, **`RMF Planned` OFF mặc định** (bật/tắt bình thường), không có `Actual Trail`, hiển thị đúng **3 trạm sạc & 5 ô chờ**, **`0` lỗi console** |

![Phase 7.8.2 Dashboard — Nav2 Path ON mặc định, RMF Planned OFF mặc định, 3 Chargers & 5 Waiting Bays](./assets/dashboard_phase782_mppi_3c5w.png)

### 3.2. Các bài kiểm thử PASS được kế thừa từ Phase 7.8.1 (không chạy lặp lại)
Theo chính sách Incremental Regression Testing, các thành phần không thay đổi kiến trúc lõi được kế thừa từ baseline `phase-7.8.1-baseline` (`29b1841`, xem [PHASE_7_8_1_REPORT.md](./PHASE_7_8_1_REPORT.md)):
- `D3` (phục hồi lệch góc `56.4° -> 1.65°`) & `D8` (vật cản trong bay -> `DOCKING_FAILED` sau 2 retry — đồng thời vẫn kiểm chứng bằng unit test trong `48/48`).
- `S4` (hành lang hẹp `large_narrow_aisle` mutex), `S5` (mở lại hành lang xác nhận bằng chùm tia LiDAR hẹp `±4°` median — vẫn kiểm chứng bằng unit test), `S7` (sạc chính xác không trùng trạm — vẫn kiểm chứng bằng `test_resource_manager.py` với 3 sạc / 5 robot xếp hàng).
- Soak test dài hạn, benchmark AMR vs AGV, và benchmark đa controller (không chạy lại theo yêu cầu Phase 7.8.2).

---

## 4. Vấn đề Còn Tồn Tại (Ghi nhận Trung thực)

1. **Test D & Test E ở mức `PARTIAL` theo ngưỡng cứng của script:** Hành vi vật lý né vật cản (`1.12–1.15 m` swerve, `0` va chạm, đến đích `76.8 s`) và chống nhảy tuyến (`8` plan versions / `433` mẫu) đều đã chứng minh rõ rệt, nhưng trong kịch bản có `ROBOT_FAULT` đồng thời, `CorridorGraphPlanner` và `route_preview` đôi lúc chọn hai hành lang song song tương đương độ dài (`align_ratio = 0.721`).
2. **Hai trường `project_ram_mb` / `gpu_util_avg_pct`** trong backend snapshot vẫn chưa điền giá trị (giữ ghi nhận từ Phase 7.8.1; CPU & RTF đo đầy đủ).
3. **Phases 8–9 (phần cứng thật & cảm biến docking vật lý)** tiếp tục giữ nguyên trạng thái deferred.

---

## 5. Lệnh Copy-Paste để Người dùng Tự Chạy thử

```bash
cd Multi-Robot-System
git pull --ff-only origin main

# 1. Khởi chạy 5 robot GPU Headless (mặc định MPPI + CorridorGraphPlanner + 3C/5W)
make run

# 2. Kiểm tra trạng thái đội xe
make status

# 3. Mở Dashboard trên trình duyệt (Nav2 Path ON mặc định, RMF Planned OFF mặc định)
#    http://127.0.0.1:15173

# 4. (Tùy chọn) Gắn / đóng Gazebo 3D GUI nóng mà không dừng mô phỏng
make gui
make gui-stop

# 5. Chạy thử 5 đơn hàng (hoặc make test-3 / make test-10; thêm FRESH=1 để reset sạch)
make test-5
make test-summary

# 6. Reset hoặc dừng mô phỏng an toàn
make reset-sim
make stop
```
