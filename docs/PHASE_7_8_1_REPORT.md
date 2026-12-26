# Báo cáo Nghiệm thu Phase 7.8.1 — Autonomous Graph-Based Navigation, Precision Docking, Traffic Safety & Manual Testing

- **Repository:** `https://github.com/thuytran05/Multi-Robot-System` (`main`)
- **Baseline:** Phase 7.8 (`3ecf355`, tag cục bộ `phase-7.8-baseline`)
- **Phạm vi vận hành:** 5 robot Differential Drive full-physics **Gazebo Harmonic 8.16.0** + **ROS 2 Jazzy** + **Nav2** + **AMCL** + **EKF** + **Native Open-RMF** trên bản đồ kho **`warehouse_large` (`36 m × 24 m`, 34 trạm)** (+ chế độ 1 robot debug `dev_1`).
- **Máy kiểm thử:** ThinkPad P15 Gen 2 (Intel Core i7-11850H 8C/16T, 31 GiB RAM, NVIDIA RTX A3000 6 GiB, Ubuntu 22.04.5 LTS, Docker 29.1.3). Các dự án khác trên host (`airport_guide_backend`, `airport_guide_frontend`) hoàn toàn không bị tác động.

---

## 1. Tóm tắt Kết quả Nghiệm thu (Evidence-Based Verdict)

| Hạng mục kiểm chứng | File bằng chứng | Kết quả | Chỉ số đo thực tế |
| --- | --- | --- | --- |
| **Unit & Frontend Tests (`make test`)** | `tests/` + `pathProjection.test.ts` | **`PASS`** | **`46 / 46 PASS`** (`36` Python pytest gồm 6 test mới `test_phase781_autonomy_docking.py` + `10` TypeScript) |
| **Plugin Registration (`CorridorGraphPlanner`)** | `ros2 plugin list` trong `warehouse_amr_ros` | **`PASS`** | `amr_navigation::CorridorGraphPlanner [base: nav2_core::GlobalPlanner]` chạy nội bộ trong từng `/<ns>/planner_server` |
| **Bộ kịch bản tập trung S1–S7 + D3/D8** | `benchmarks/results/phase781_scenarios_s1_s7.json` | **`PASS (8 / 8)`** | `S1` (1 goal/leg, 0 rack cut), `S2` (0 stops, `0.06°`/`0.03°`), `D3` (phục hồi lệch `56.4° -> 1.65°`), `D8` (vật cản trong bay -> `DOCKING_FAILED` sau 2 retry, 0 false pickup), `S3/S6` (`4/4`, wide passing, `min_obb=0.476m`), `S4` (hành lang hẹp `0` col/deadlock), `S5` (rào chắn vật lý -> giữ `CLEARING` quá TTL -> mở lại bằng LiDAR thực), `S7` (`CHARGER_7`/`CHARGER_8` `0.05°`/`0.07°`) |
| **Nghiệm thu E2E 5 robot, 10 đơn (S8)** | `benchmarks/results/phase781_10task_uat.json` | **`PASS`** | **`10 / 10`** (`TASK-0001..0010`, `pending=0, active=0`, `3/2/3/1/1`), **`CorridorGraphPlanner`**, `596` mẫu Nav2 path `0` rack violations (`max_off_graph=0.63m`), **`28 / 28` dockings (`20/20` work ops) `100%` verified** (`mean_pos=0.0531m`, `max_pos=0.0766m`, `mean_yaw=0.21°`, `max_yaw=0.97°`), **`0` collisions**, **`min_obb_clearance = +0.091 m`**, `0` deadlocks/livelocks/detours, **`RTF = 0.998`**, `Host CPU 54.1%`, `Proj CPU 46.4%` |
| **Kiểm chứng Trình duyệt Dashboard** | `docs/assets/dashboard_phase781_graph_nav.png` | **`PASS`** | Light Theme `#F1F5F9`/`#FFFFFF`, 2 toggle tuyến (`RMF Planned` ON, `Nav2 Path` OFF, không có Actual Trail), 5 đường `Nav2 Path` bám thẳng hành lang bo góc mượt không cắt chéo, mũi tên hướng trạm trong `Corridors` overlay, `Testing Tools` gập mặc định (`+1/+3/+5/+10`), wheel zoom `scrollY=0`, Inspector hiện `CorridorGraphPlanner` & `Docking State (Δp, Δψ)`, **`0` lỗi console** |

---

## 2. Phân tích Nguyên nhân Gốc (Phase 7.8) & Thay đổi Kiến trúc (Phase 7.8.1)

### 2.1. Ba nguyên nhân gốc phát hiện sau Phase 7.8
1. **Nav2 Global Path cắt chéo ngoài hành lang:** Ở Phase 7.8, `fleet_adapter_node.py` gửi các guide pose thưa (`>= 6.0 m`, hoặc chỉ gửi điểm cuối nếu `<= 8.5 m`) qua `NavigateThroughPoses`, trong khi từng robot vẫn dùng `nav2_navfn_planner::NavfnPlanner` (grid A* tự do trên toàn bộ không gian trống). Do đó Navfn thường xuyên nối đường chéo qua giao lộ rộng hoặc mép trạm lân cận thay vì đi theo đúng mạng lưới làn có hướng.
2. **Xung đột chồng lấn OBB (`-0.206 m`) & bão hủy goal khi `coop_yield`:** Bộ lọc `if o_vel < 0.12 or rid > other_id` ở cuối Phase 7.8 tạo ra điều kiện đối xứng khiến hai robot cùng dừng rồi gửi chuỗi `hold_traffic` hủy/tái tạo Nav2 goal liên tục. Đồng thời, khi rào chắn vật lý xuất hiện không có trên static map, trọng số `z_hit=0.80 / z_rand=0.05` và `alpha1..4=0.15` của AMCL có thể kéo đám mây hạt lệch vào mép kệ hàng bên cạnh.
3. **Mở lại hành lang mù theo TTL & thiếu kiểm soát tư thế dừng (Precision Docking):** Cơ chế `tick_blockages()` ở Phase 7.8 tự động chuyển `TEMPORARY_OBSTACLE -> CLEARING -> CLEAR` sau TTL mà chưa cần cảm biến robot xác nhận rào chắn đã biến mất; và robot chỉ kiểm tra bán kính điểm cuối (`xy_goal_tolerance`) nên hướng đầu/đuôi tại trạm `INBOUND` / `SORTING` / `CHARGER` / `WAIT` không chuẩn xác cho thao tác lấy/trả hàng hay tiếp điểm sạc thực tế.

### 2.2. Kiến trúc Trước (Phase 7.8) vs Sau (Phase 7.8.1)

| Tầng trách nhiệm | Phase 7.8 (Trước) | Phase 7.8.1 (Sau — Autonomous Graph-Based AMR) |
| --- | --- | --- |
| **Fleet Server / Open-RMF** | Tính guide poses trung gian (`_build_continuous_segment`) rồi đẩy mảng pose `NavigateThroughPoses` xuống từng robot | **Chỉ điều phối chiến lược:** quản lý đơn hàng, Open-RMF schedule/negotiation/mutex, tài nguyên 34 trạm (OBB), trạng thái tắc nghẽn hành lang (`/fleet/corridor_constraints`, `TRANSIENT_LOCAL`) và gửi **1 đích mission-leg + `dock_station`** duy nhất |
| **Per-Robot Global Planner (`/<ns>/planner_server`)** | `nav2_navfn_planner::NavfnPlanner` (grid A* không hiểu mạng lưới làn có hướng) | **Native C++ `amr_navigation::CorridorGraphPlanner`** (`nav2_core::GlobalPlanner` plugin) đọc trực tiếp nguồn chân lý thống nhất `config/warehouse/warehouse_large_layout.yaml` + `/fleet/corridor_constraints`, tự lập Global Path theo đồ thị có hướng, bo góc Bezier kiểm tra costmap, phát `/<ns>/plan` & `/<ns>/corridor_plan_meta` |
| **Per-Robot Local Control & Docking (`/<ns>/robot_agent`)** | DWB (`min_vel_x: 0.0`) dừng theo `xy_goal_tolerance` lỏng | **DWB (`min_vel_x: -0.15`) + `PrecisionDockingController`** thực hiện chuỗi `NAVIGATING_TO_STATION -> PRE_DOCKING -> ALIGNING -> DOCKING -> DOCKED -> UNDOCKING` (`reverse_in`, pullout hiệu chỉnh lệch ngang phi toàn vẹn, khóa kiểm tra đa điều kiện trước khi cho phép pickup/dropoff/charge/park) |
| **Tương tác giao thông cục bộ** | `coop_yield` hủy Nav2 goal (`hold_traffic`) dễ gây kẹt chéo | **Asymmetric Cooperative Speed Governor** (`set_coop_speed_scale`): thứ tự ưu tiên toàn phần bất đối xứng + trễ hysteresis (`1.05 / 0.78 / 1.18 m`) + chống đói (`6.0 s`), giảm tốc mượt, **0 lần hủy Nav2 goal** |
| **Mở lại hành lang bị chặn** | Tự xóa sau TTL | **Sensor-Verified Reopening:** hết TTL chỉ sang `CLEARING` (`needs_verification=True`), chỉ mở lại `CLEAR` khi 8 tia LiDAR hẹp (`±4.0°`, `median`) của robot đi ngang xác nhận thông thoáng; nếu vẫn thấy vật cản -> nâng lên `PERSISTENT_BLOCKAGE` |

Kiến trúc này sẵn sàng cho giai đoạn Sim2Real (Phases 8–9): toàn bộ định vị (AMCL+EKF), Global Planner theo đồ thị (`CorridorGraphPlanner`), Local Controller (DWB), và `PrecisionDockingController` đều nằm trọn trong namespace độc lập `/robot_XX/*` (có thể triển khai trực tiếp trên từng Raspberry Pi + ESP32).

---

## 3. Thiết kế `CorridorGraphPlanner` (C++ `nav2_core::GlobalPlanner`) vs `nav2_route`

### 3.1. Lý do chọn C++ `nav2_core::GlobalPlanner` Plugin thay vì `nav2_route`
- Trên ROS 2 Jazzy (`navigation2 1.3.14`), triển khai `nav2_route` đòi hỏi thêm **5 lifecycle node** (`route_server` cho mỗi robot), phải sinh và duy trì thêm định dạng bản đồ GeoJSON tách biệt với `warehouse_large_layout.yaml`, và cần chỉnh sửa Behavior Tree cho mọi nhánh replan.
- Ngược lại, plugin C++ **`amr_navigation::CorridorGraphPlanner`** (`ros2_ws/src/amr_navigation/src/corridor_graph_planner.cpp`, biên dịch thành `libamr_corridor_graph_planner.so`) cắm thẳng vào `nav2_core::GlobalPlanner` của `/<ns>/planner_server` hiện có:
  - **0 tiến trình ROS bổ sung**, thời gian lập đường `< 1 ms`.
  - Đọc **cùng một tệp nguồn chân lý** `config/warehouse/warehouse_large_layout.yaml` như Open-RMF và Dashboard.
  - Có thể bật/tắt so sánh ngay bằng tham số launch `planner_type:=corridor_graph` (mặc định) hoặc `planner_type:=navfn`.

### 3.2. Thuật toán lập đường theo mạng lưới trên từng robot
1. **Lọc động theo ràng buộc giao thông:** Nhận `/fleet/corridor_constraints` (`TRANSIENT_LOCAL`), loại cứng mọi cạnh trong `blocked_edges` và các cạnh thuộc mutex hành lang hẹp đang bị robot khác nắm giữ (`mutex_owners`).
2. **Chiếu đa nguồn lên cạnh đồ thị (Edge-Projected Multi-Source Dijkstra):** Chiếu `start` lên các cạnh hợp lệ gần nhất và ưu tiên theo hướng tiến tới đích, tránh hoàn toàn hiện tượng "móc ngược" (backward hook) về nút đứng sau lưng robot.
3. **Kiểm tra costmap đoạn vào (Entry-Segment Costmap Check):** Quét `2.2 m` đầu tiên trên `global_costmap` để không bao giờ chọn cạnh có rào chắn vật lý ngay trước mũi robot.
4. **Cấm cắt qua trạm terminal không liên quan:** Loại bỏ mọi nút thuộc các trạm `INBOUND`, `SORTING`, `CHARGER`, `WAIT` không phải là trạm xuất phát hoặc trạm đích hiện tại khỏi tập đỉnh trung gian của Dijkstra.
5. **Bo góc Bezier có kiểm chứng Costmap & Rải điểm dày `0.05 m`:** Mọi góc cua được bo bằng đường cong Bezier bậc 2 (`fillet_radius = 0.48 m`), chỉ chấp nhận điểm bo khi chi phí trên `global_costmap` `< 140` (nếu gần vật cản/kệ sẽ thu bán kính tự động) rồi phát `nav_msgs/Path` dày `0.05 m` trên `/<ns>/plan` kèm metadata JSON trên `/<ns>/corridor_plan_meta` để Fleet Adapter đồng bộ với Open-RMF.

---

## 4. Precision Docking & Kiểm soát Hướng Đỗ trên 34 Trạm

### 4.1. Nguồn chân lý thống nhất (`warehouse_large_layout.yaml`)
Tất cả **34 trạm** (`INBOUND_1..6`, `SORTING_A..H`, `CHARGER_1..8`, `WAIT_1..12`) được định nghĩa đầy đủ thuộc tính docking trong `config/warehouse/warehouse_large_layout.yaml` và đồng bộ sang `config/warehouse/warehouse_large_stations.yaml` qua `scripts/generate_warehouse_assets.py`:
- `approach_pose`: điểm tiền tiếp cận ngoài miệng trạm (cách tâm trạm `0.85–1.05 m` dọc trục hành lang).
- `docking_pose`: `(x, y, yaw)` chuẩn công nghiệp (mọi trạm dùng `entry_mode: reverse_in` — lùi đuôi vào trạm để cảm biến/mặt trước hướng ra hành lang sẵn sàng xuất phát thẳng).
- `approach_direction`, `departure_direction`, `docking_speed_mps`, `position_tolerance_m` (`0.08 m` cho `INBOUND`/`SORTING`, `0.07 m` cho `CHARGER`, `0.09 m` cho `WAIT`), và `angular_tolerance_deg` (`4.5°` / `4.0°` / `5.0°`).

### 4.2. Máy trạng thái `PrecisionDockingController` & Kiến trúc sẵn sàng Sim2Real
Triển khai tại `ros2_ws/src/amr_robot_agent/amr_robot_agent/docking_controller.py`:
- **Chuỗi trạng thái:** `NAVIGATING_TO_STATION -> PRE_DOCKING -> ALIGNING -> DOCKING -> DOCKED -> UNDOCKING` (và trạng thái lỗi có giới hạn `DOCKING_FAILED`).
- **Tự động xử lý lệch ngang phi toàn vẹn (Nonholonomic Lateral Re-approach):** Nếu robot lệch ngang khỏi tâm trạm vượt ngưỡng khi chuẩn bị lùi vào, bộ điều khiển tự động tiến thẳng ra tối thiểu `along >= 0.48 m` trong khi lái về đường tâm trạm trước khi căn góc và lùi vào lại.
- **Bảo vệ vật cản trong bay có giới hạn:** Giám sát LiDAR phía sau trong lúc lùi; nếu phát hiện vật cản cản bay -> dừng an toàn, thử lại tối đa 2 lần rồi chuyển `DOCKING_FAILED` (tuyệt đối không xác nhận lấy/trả hàng giả).
- **Cổng kiểm chứng đa điều kiện (Verification Gate):** Fleet Adapter chỉ cho phép thực hiện `pickup`, `dropoff`, `charge`, hoặc `park` khi `docking_state == "DOCKED"`, `pos_err_m <= pos_tol_m`, `yaw_err_deg <= ang_tol_deg`, và vận tốc dừng ổn định (`|v|, |w| ~ 0`), ghi nhật ký chi tiết vào `docking_records`.
- **Sẵn sàng Sim2Real (Phases 8–9):** Định nghĩa sẵn `DockingSensorInterface` / `DockingSensorSample` cho phép ghép cảm biến thật (AprilTag/ArUco, cảm biến tiệm cận, công tắc chạm, bắt tay điện áp trạm sạc, cảm biến nâng hàng) mà không thay đổi FSM lõi.

---

## 5. Kết quả Kiểm chứng Thực nghiệm Chi tiết

### 5.1. Bộ Kịch bản Tập trung S1–S7 + D3/D8 (5 Robot Gazebo Full Physics)
Nguồn dữ liệu gốc: `benchmarks/results/phase781_scenarios_s1_s7.json` (`dwb`, `corridor_continuous`, `CorridorGraphPlanner`).

| Kịch bản | Mục tiêu kiểm chứng | Kết quả | Bằng chứng đo thực tế |
| --- | --- | --- | --- |
| **S1 — Autonomous Graph Planning** | Robot tự lập Global Path theo đồ thị, 1 goal/leg, không cắt qua kệ | **`PASS`** | `TASK-0001` (`robot_01`): `nav2_goals_sent_for_2leg_task = 2` (đúng 1 goal/chặng), `56` mẫu Nav2 path kiểm toán, `max_off_graph_m = 0.574 m`, **`rack_violations = 0`** |
| **S2 — Continuous Tracking & Precision Docking** | Di chuyển liên tục `0` dừng thừa + kiểm chứng góc/vị trí tại `INBOUND_2` & `SORTING_G` | **`PASS`** | `unnecessary_stops = 0`; quan sát đủ `[ALIGNING, DOCKING, DOCKED, UNDOCKING]`; `INBOUND_2` pickup: `pos_err = 0.0515 m`, **`yaw_err = 0.06°`**; `SORTING_G` dropoff: `pos_err = 0.0526 m`, **`yaw_err = 0.03°`** |
| **D3 — Bad-Yaw Live Recovery** | Xoay lệch cố ý `robot_01` tới `56.4°` ngay tại `WAIT_1` trong Gazebo | **`PASS`** | Vòng kín `ALIGNING -> DOCKED` tự hội tụ về **`final_yaw_err = 1.65°`**, `final_pos_err = 0.0321 m` |
| **D8 — Obstructed Docking Bay Guard** | Spawn thùng vật lý chắn bên trong `INBOUND_1` trong Gazebo | **`PASS`** | LiDAR sau phát hiện ở `0.45 m`, **chặn hoàn toàn false pickup**, chuyển `DOCKING_FAILED` có giới hạn sau 2 lần thử (`Docking bay INBOUND_1 obstructed (min_rear=0.45m) after 2 retries`) |
| **S3 / S6 — Wide Corridor Passing & Intersections** | Nhiều robot chạy song song/ngược chiều trên hành lang rộng `2.6 m` và qua giao lộ | **`PASS`** | **`4 / 4`** đơn hoàn thành, `wide_simultaneous_observed = True`, `new_collisions = 0`, `min_obb_clearance = 0.476 m`, `14 / 14` dockings verified (`max_yaw_err = 1.55°`) |
| **S4 — Narrow Corridor Coordination** | Hai robot ngược chiều tranh hành lang hẹp `1.4 m` (`NARROW_AISLE_1`) | **`PASS`** | **`2 / 2`** đơn hoàn thành, `new_collisions = 0`, `deadlock_count = 0` |
| **S5 — Physical Obstacle & Sensor-Verified Reopen** | Spawn rào chắn tại `(13.8, 9.0)`, kiểm tra reroute, giữ chặn quá TTL, gỡ rào chắn và mở lại bằng LiDAR thực | **`PASS`** | `robot_01` phát hiện bằng LiDAR (`d = 0.53 m`) -> chặn `I_X1_NAR_EB -> I_X1_W1_SW` (`TEMPORARY_OBSTACLE`), reroute hoàn thành `SORTING_C`; quá TTL `25 s` giữ trạng thái `CLEARING` (`stayed_blocked_past_ttl = True`, 0 auto-clear mù); sau khi gỡ rào chắn, `robot_03` đi ngang xác nhận bằng chùm tia LiDAR hẹp `±4°` -> mở lại `CLEAR` (`sensor_verified_reopen = True`) |
| **S7 — Charging Precision Docking** | Hai robot đi sạc đồng thời | **`PASS`** | `robot_01` (`CHARGER_7`: `pos_err = 0.0538 m`, `yaw_err = 0.05°`) & `robot_03` (`CHARGER_8`: `pos_err = 0.0440 m`, `yaw_err = 0.07°`) sạc song song tại 2 trạm riêng biệt, `0` double-booking |

### 5.2. Nghiệm thu Cuối S8 — 5 Robot, 10 Đơn E2E (Full Physics Gazebo)
Nguồn dữ liệu gốc: `benchmarks/results/phase781_10task_uat.json` (`seed = 781`, `dwb`, `CorridorGraphPlanner`, `corridor_continuous`).

| Nhóm chỉ số | Chỉ số | Kết quả đo thực tế |
| --- | --- | --- |
| **Kết luận & Hoàn thành** | Verdict / Hoàn thành / Backlog cuối | **`PASS`** · **`10 / 10`** (`TASK-0001..TASK-0010`) · `pending = 0`, `active = 0` |
| **Phân bổ theo robot** | `robot_01..05` | `robot_01: 3`, `robot_02: 2`, `robot_03: 3`, `robot_04: 1`, `robot_05: 1` |
| **Hiệu suất vận hành** | Makespan / Throughput / Avg Task / Quãng đường | `748.1 s` · `48.1 tasks/hr` · `171.2 s/đơn` · `841.29 m` (`84.13 m/đơn`, deadhead `49.8%`) |
| **Hiệu quả điều hướng** | Global Planner / Nav2 Goals / Dừng thừa / Replans | **`CorridorGraphPlanner`** · `33` goals · `3` stops · `76` replans · `387` RMF itineraries · `4` negotiations |
| **Tuân thủ mạng lưới** | Nav2 Path Samples / Max Off-Graph / Rack Violations | **`596` mẫu kiểm toán** · `max_off_graph = 0.63 m` · **`0` rack violations** |
| **Precision Docking** | Verified / Pos Error (Mean/Max) / Yaw Error (Mean/Max) | **`28 / 28` (`20 / 20` work ops) `100%` verified** · Pos `0.0531 m / 0.0766 m` (`<= 0.08 m`) · Yaw **`0.21° / 0.97°`** (`<= 4.5°`) |
| **An toàn tuyệt đối** | Collisions / Min OBB Clearance / Deadlocks / Detours | **`0` collisions** · **`min_obb_clearance = +0.091 m`** (0 OBB overlap) · `0` deadlocks · `0` livelocks · `0` detours |
| **Tài nguyên Runtime** | Gazebo RTF / Host CPU Avg / Project CPU (Avg/Peak) | **`RTF = 0.998`** · Host CPU `54.1%` · Project CPU `46.4%` avg (`63.4%` peak) |

#### Bảng Sai số Docking Thực đo cho Đủ 20 Thao tác Lấy/Trả hàng trong S8 (`phase781_10task_uat.json`)
| Sim Time (s) | Robot | Mã đơn | Thao tác | Trạm | `Δx (m)` | `Δy (m)` | `Δp (m)` | `Δψ (°)` | Verified |
| ---: | --- | --- | --- | --- | ---: | ---: | ---: | ---: | :---: |
| 42.75 | `robot_01` | `TASK-0001` | pickup | `INBOUND_2` | +0.028 | -0.030 | 0.0410 | 0.11° | ✅ |
| 72.00 | `robot_02` | `TASK-0005` | pickup | `INBOUND_5` | +0.051 | +0.005 | 0.0512 | 0.00° | ✅ |
| 79.00 | `robot_03` | `TASK-0004` | pickup | `INBOUND_4` | +0.052 | -0.044 | 0.0681 | 0.34° | ✅ |
| 128.75 | `robot_04` | `TASK-0010` | pickup | `INBOUND_1` | +0.047 | -0.018 | 0.0503 | 0.06° | ✅ |
| 157.75 | `robot_02` | `TASK-0005` | dropoff | `SORTING_C` | -0.046 | +0.022 | 0.0510 | 0.55° | ✅ |
| 158.25 | `robot_01` | `TASK-0001` | dropoff | `SORTING_D` | -0.047 | -0.022 | 0.0519 | 0.03° | ✅ |
| 166.50 | `robot_05` | `TASK-0003` | pickup | `INBOUND_5` | +0.051 | -0.015 | 0.0532 | 0.00° | ✅ |
| 167.50 | `robot_03` | `TASK-0004` | dropoff | `SORTING_H` | -0.049 | -0.005 | 0.0493 | 0.02° | ✅ |
| 245.25 | `robot_04` | `TASK-0010` | dropoff | `SORTING_F` | -0.049 | -0.004 | 0.0492 | 0.15° | ✅ |
| 251.50 | `robot_05` | `TASK-0003` | dropoff | `SORTING_B` | -0.047 | +0.021 | 0.0515 | 0.03° | ✅ |
| 268.00 | `robot_03` | `TASK-0008` | pickup | `INBOUND_4` | +0.051 | +0.009 | 0.0518 | 0.17° | ✅ |
| 285.50 | `robot_02` | `TASK-0002` | pickup | `INBOUND_5` | +0.048 | +0.022 | 0.0528 | 0.06° | ✅ |
| 308.50 | `robot_01` | `TASK-0009` | pickup | `INBOUND_1` | +0.023 | -0.043 | 0.0488 | 0.29° | ✅ |
| 365.00 | `robot_02` | `TASK-0002` | dropoff | `SORTING_D` | -0.051 | -0.027 | 0.0577 | 0.72° | ✅ |
| 371.75 | `robot_03` | `TASK-0008` | dropoff | `SORTING_A` | -0.050 | -0.003 | 0.0501 | 0.03° | ✅ |
| 412.00 | `robot_01` | `TASK-0009` | dropoff | `SORTING_C` | -0.045 | -0.029 | 0.0535 | 0.15° | ✅ |
| 494.00 | `robot_01` | `TASK-0006` | pickup | `INBOUND_1` | +0.049 | -0.015 | 0.0512 | 0.06° | ✅ |
| 582.75 | `robot_01` | `TASK-0006` | dropoff | `SORTING_D` | -0.048 | +0.022 | 0.0528 | 0.15° | ✅ |
| 669.50 | `robot_03` | `TASK-0007` | pickup | `INBOUND_4` | +0.064 | +0.042 | 0.0766 | 0.97° | ✅ |
| 748.25 | `robot_03` | `TASK-0007` | dropoff | `SORTING_D` | -0.050 | +0.001 | 0.0500 | 0.26° | ✅ |

*(Bổ sung thêm 8 lần đỗ chính xác vào các ô `WAIT_5/8/9/10/11/12` đều `verified = true`, sai số góc `0.01°–0.47°`.)*

---

## 6. Kiểm chứng Trực quan Dashboard & Bộ Công cụ Manual Testing

![Phase 7.8.1 Live Dashboard — CorridorGraphPlanner Nav2 Paths, Station Orientation Overlay & Collapsible Testing Tools](./assets/dashboard_phase781_graph_nav.png)

- **Kiểm chứng trực tiếp trên trình duyệt (`http://127.0.0.1:15173`):**
  - Toàn bộ 5 đường **Nav2 Path** (nét liền theo màu riêng của 5 robot) bám thẳng trục hành lang hai chiều với góc bo mượt `0.48 m`, **không có bất kỳ đường cắt chéo nào qua kệ hàng hay trạm khác**.
  - Giữ đúng 2 nút bật/tắt tuyến đường (`RMF Planned` bật mặc định, `Nav2 Path` tắt mặc định, không có `Actual Trail`).
  - Lớp debug `Corridors` (tắt mặc định) khi bật lên hiển thị rõ mũi tên hướng đỗ mục tiêu tại các trạm cùng polygon hành lang và điểm chờ.
  - Thanh Inspector và Tooltip hiển thị trực tiếp `Global Planner: CorridorGraphPlanner` và `Docking State` kèm `(Δp, Δψ)`.
  - Bảng **Testing Tools** (`frontend/src/components/TestingToolsPanel.tsx`) mặc định **gập gọn**, khi mở cho phép tạo nhanh `+1 / +3 / +5 / +10` đơn (không có nút 20/50), chọn kịch bản/seed, xem tiến độ và cảnh báo bất thường, Export JSON, và nút `Reset Session` có hộp thoại xác nhận.
  - Wheel zoom giữ nguyên `scrollY = 0 px`, **`0` lỗi JS console**.
- **Bộ công cụ dòng lệnh gọn (`Makefile` + `scripts/manual_test.py`):** Bổ sung `make run`, `make gui`, `make gui-stop`, `make status`, `make reset-sim`, `make stop`, `make test-3`, `make test-5`, `make test-10` (mặc định `inject`, thêm `FRESH=1` để reset sạch), và `make test-summary`. Kết quả test thủ công lưu theo timestamp tại `benchmarks/manual_runs/` (đã đưa vào `.gitignore`) với khóa `flock` chống chạy đè. Chi tiết hướng dẫn từng bước xem [docs/MANUAL_TEST_GUIDE.md](./MANUAL_TEST_GUIDE.md).

---

## 7. Giới hạn Còn Tồn Tại (Ghi nhận Trung thực)

1. **Trade-off tốc độ của Precision Docking & tranh chấp trạm đơn theo seed:** Dưới `seed=781`, có 4 đơn cùng lấy từ `INBOUND_1` và 4 đơn cùng trả về `SORTING_D` dẫn đến xếp hàng tuần tự tự nhiên tại bay đơn (`makespan = 748.1 s`). Thêm vào đó, chu trình `PRE_DOCKING -> ALIGNING -> DOCKING -> UNDOCKING` bổ sung `~12–15 s` mỗi lần dừng trạm so với cơ chế dừng lỏng Phase 7.8 — đây là đánh đổi có chủ đích để đạt sai số công nghiệp (`<= 7.7 cm`, `<= 0.97°`, `0` OBB overlap).
2. **Hai trường `project_ram_mb` và `gpu_util_avg_pct` trả `null` trong `phase781_10task_uat.json`:** Do sampler phía backend không đọc được 2 trường phụ này trong container hiện tại (`make status` cũng hiện `Proj RAM: N/A MB`); cần kiểm tra lại mount cgroup memory / `nvidia-smi` trong `warehouse_amr_backend` ở đợt bảo trì kế tiếp (Host/Project CPU và Gazebo RTF vẫn đo đầy đủ: `Host 54.1%`, `Proj 46.4%`, `RTF 0.998`).
3. **Phục hồi deadlock cưỡng bức trong hành lang hẹp:** Cơ chế cấp 3 (`plan_narrow_recovery` + kiểm tra khoảng trống phía sau + nâng cấp `OPERATOR_ASSIST_REQUIRED` có giới hạn retry) đã được kiểm chứng đầy đủ qua unit test (`test_phase78_narrow_corridor_tier2_reroute_and_tier3_bounded_recovery`); trong kịch bản Gazebo thực `S4`, lớp phòng ngừa cấp 1 (native RMF mutex) đã ngăn chặn xung đột trước khi vào hành lang (`0` va chạm, `0` deadlock).
4. **Cảm biến docking phần cứng & Phases 8–9:** Giao diện `DockingSensorInterface` đã hoàn thiện và sẵn sàng tích hợp cảm biến thật (AprilTag, công tắc hành trình, điện áp sạc, nâng hàng), nhưng chưa triển khai trên robot thật và chưa kiểm chứng clean-install trên máy vật lý thứ hai.
