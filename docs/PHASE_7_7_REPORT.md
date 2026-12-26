# Báo cáo Nghiệm thu Phase 7.7 — AMR Autonomy, Traffic Coordination & Route Integrity

- **Dự án:** `warehouse_amr_system` (`https://github.com/thuytran05/Multi-Robot-System`)
- **Baseline:** Phase 7.6 (`902a4a3`)
- **Cấu hình tiêu chuẩn:** 5 robot Differential Drive trên Gazebo Harmonic full physics (`warehouse_large` `36 m × 24 m`), ROS 2 Jazzy, Nav2, AMCL, EKF, Native Open-RMF (`rmf_traffic_schedule`, `rmf_traffic_blockade`, `rmf_mutex_group_supervisor`, `rmf_task_dispatcher`, `EasyFullControl`), NVIDIA RTX A3000 GPU, Dashboard Industrial Light Theme.
- **Ngày hoàn thành:** 2026-12-26
- **Kết luận tổng thể:** **`PASS`** — `38/38` unit tests PASS (`28` pytest + `10` Node TS), **`6/6` kịch bản AMR (`S1–S6`) PASS** trên Gazebo full physics, **UAT 10 đơn hàng E2E `PASS`** (`10/10` hoàn thành, `0` va chạm Center/OBB, `0` deadlock, `0` lỗi toàn vẹn tuyến trong `1,149` lượt kiểm tra, `0` vi phạm tài nguyên, `8/8` charger `AVAILABLE`, `RTF = 1.000`, `min_obb_clearance = 0.235 m`, RAM phẳng `2.83 GB`, CPU dự án `38.8%`).

---

## 1. Kết quả Audit Kiến trúc Cũ (Baseline `902a4a3`)

Luồng điều phối hiện hữu được kiểm toán xuyên suốt:

`WMS (wms_task_node / Dashboard) → TaskEngine → Open-RMF rmf_task_dispatcher → Open-RMF EasyFullControl + Traffic Schedule + Blockade + Mutex Supervisor → FleetAdapterNode + StationResourceManager → RobotAgentNode (20 Hz LiDAR Guard) → Nav2 (Navfn + RPP + Costmap) → Gazebo DiffDrive`.

| Trách nhiệm | Thực trạng ở Phase 7.6 (`902a4a3`) | Điểm yếu kiến trúc đã xác định |
| --- | --- | --- |
| **Chọn robot nhận nhiệm vụ** | `rmf_task_dispatcher` đấu thầu theo thời gian hoàn thành đồ thị, chỉ chặn pin cứng tại `<= 25%`. | Robot pin biên (`26–30%`) vẫn có thể thắng đơn xuyên kho vượt mức dự phòng pin; chưa cân nhắc chi phí chạy rỗng (deadhead) đa yếu tố hay cân bằng tải. |
| **Tuyến đường chiến lược** | Open-RMF `ItinerarySet` + ghép đuôi `route_planner.py`. | **Nguyên nhân gốc lỗi RMF Planned vòng vèo:** (1) Không xóa `rmf_itinerary_xy` khi đổi leg (`pickup → dropoff`, `vacate → task`, `charge`) nên đuôi đồ thị bị ghép nối tiếp từ itinerary của nhiệm vụ cũ; (2) không cắt đoạn đã đi qua phía sau robot; (3) không bỏ qua bản tin `itinerary_version` trễ thứ tự và chưa lắng nghe `itinerary_extend`/`itinerary_reached`/`itinerary_delay`; (4) trộn chung đoạn RMF đã xác nhận với đoạn dự đoán đồ thị trên cùng 1 kiểu nét. |
| **Quyền vào vùng xung đột & trạm** | Chỉ 3 đoạn hành lang hẹp `x=10.5` có RMF `mutex`; `StationResourceManager` chỉ quản lý `CHARGER_*` & `WAIT_*`. | Các đoạn hành lang hai chiều đơn tâm (`Wide Aisle 1/2`) và 22 trạm làm việc/sạc chưa có native RMF `mutex`; `INBOUND_*`/`SORTING_*` được giải phóng ngay khi xong task dù footprint robot chưa rời trạm; `vicinity = 0.50 m` và `max_delay` mặc định `10 s` khiến khoảng cách OBB tối thiểu còn sát (`0.104 m`). |
| **Vật cản động & hành lang bị chặn** | Nav2 tránh cục bộ qua `ObstacleLayer`, nhưng khi hành lang bị chặn hoàn toàn, Nav2 tự tìm đường vòng không báo Open-RMF hoặc adapter lặp lại đúng waypoint bị chặn. | Thiếu ranh giới rõ giữa **local avoidance** (Nav2 tự né trong cùng hành lang) và **global rerouting** (báo Open-RMF tránh hành lang bị chặn cho toàn đội); robot lỗi giữa hành lang chưa tự động cô lập làn trên Open-RMF. |

---

## 2. Nguyên nhân Gốc & Kiến trúc Sau Khi Sửa

### 2.1. P0 — Toàn vẹn Tuyến `RMF Planned Route` (Nguyên tử, Không vòng lặp, Tách Confirmed vs Preview)
- **Tái cấu trúc [`route_planner.py`](../ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/route_planner.py):**
  - `build_mission_leg_route_bundle()` tách minh bạch `rmf_confirmed_xy` (lịch trình Open-RMF đã xác nhận) và `graph_preview_xy` (phần dự kiến trên đồ thị có hướng tới đích nhiệm vụ thực sự).
  - Tự động loại bỏ itinerary cũ/lệch mục tiêu (ví dụ kết thúc tại trạm cũ hoặc lệch quá `2.0 m`), cắt toàn bộ phần đường đã đi qua phía sau robot (`_trim_passed_prefix`), khử mọi vòng kẹp tóc/giật lùi (`remove_hairpin_loops`), và cấm nhánh preview đi xuyên các trạm không liên quan.
- **Đổi chặng nguyên tử & đầy đủ topic Open-RMF trong [`fleet_adapter_node.py`](../ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/fleet_adapter_node.py):**
  - Lắng nghe đủ `/rmf_traffic/itinerary_set`, `/rmf_traffic/itinerary_extend`, `/rmf_traffic/itinerary_reached`, `/rmf_traffic/itinerary_delay`, `/rmf_traffic/itinerary_clear` và kiểm soát đơn điệu `(rmf_plan_id, rmf_itinerary_version)`.
  - Mọi chuyển chặng (`TO_PICKUP`, `TO_DROPOFF`, `TO_CHARGER`, `VACATE`, `IDLE`, `CANCEL`, `FAULT`) đều đi qua `_set_mission_leg()` để xóa sạch dữ liệu cũ và tăng `mission_route_seq` nguyên tử.
- **Hiển thị trung thực trên [`LiveMapCanvas.tsx`](../frontend/src/components/LiveMapCanvas.tsx):**
  - Giữ đúng **2 nút bật/tắt** (`RMF Planned` ON mặc định, `Nav2 Path` OFF mặc định, **không** bổ sung Actual Trail).
  - Vẽ phần **RMF Confirmed** bằng nét đứt rõ (`[10, 5]`, độ đậm `0.94`) và phần **Graph Preview** chưa xác nhận bằng nét chấm nhẹ (`[3, 5]`, độ đậm `0.48–0.52`), dùng `mission_leg_id` trong `versionKey` để reset tiến độ nguyên tử khi đổi chặng.

### 2.2. P0 — Điều phối Giao thông Chủ động (Native Open-RMF Mutex + Unified OBB Resource Manager)
- **Native Open-RMF Mutex không deadlock ([`warehouse_large_layout.yaml`](../config/warehouse/warehouse_large_layout.yaml), [`generate_warehouse_assets.py`](../scripts/generate_warehouse_assets.py)):**
  - Gắn `mutex: station_<ID>` cho toàn bộ 22 trạm đầu cuối (`INBOUND_1..6`, `SORTING_A..H`, `CHARGER_1..8`) và `mutex` theo đoạn cho toàn bộ hành lang hai chiều đơn tâm (`large_narrow_s/m/n`, `large_wide1_s/m/n`, `large_wide2_s/m/n`). Mọi vùng mutex đều cách nhau bởi các giao lộ `is_holding_point: true` không gắn mutex -> triệt tiêu chu trình giữ-và-chờ (deadlock-free).
  - Nâng `vicinity: 0.50 → 0.62 m` ([`fleet_config.yaml`](../config/rmf/fleet_config.yaml)) và đặt `fc.max_delay = 8.0 s` để Open-RMF phát hiện trễ sớm và đàm phán chủ động trước giao lộ.
  - Đồng bộ trực tiếp `/mutex_group_states` từ `rmf_mutex_group_supervisor` lên `traffic.mutex_owners` và trạng thái `blocking_resource` / `blocking_robot` / `negotiation_state` trên Dashboard.
- **Mở rộng [`StationResourceManager`](../ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/resource_manager.py) sang đủ 4 loại trạm (`inbound`, `sorting`, `charger`, `waiting`):**
  - Trạm `INBOUND_*` và `SORTING_*` nay dùng chung kiểm tra OBB 2D + trễ giải phóng `EXIT_OBB_GAP_M = 0.25 m`: không bao giờ giao đơn mới vào trạm khi footprint robot cũ chưa thực sự rời khỏi trạm.
  - Bổ sung đơn `PENDING` vào `targeted_bays` trong `_maybe_vacate_idle_robots()` để robot rảnh rời trạm ngay lập tức (0 s chờ) khi có đơn chờ cần trạm đó.

### 2.3. P1 — Năng lực AMR Thực sự & Chỉ số Vận hành
- **Phân biệt Local Avoidance vs Global Coordinated Rerouting ([`robot_agent_node.py`](../ros2_ws/src/amr_robot_agent/amr_robot_agent/robot_agent_node.py), [`fleet_adapter_node.py`](../ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/fleet_adapter_node.py)):**
  - Robot dùng 100% cảm biến LiDAR 2D + Nav2 costmap (không nhận tọa độ vật cản từ simulator). Vật cản nhỏ được Nav2 tự tránh cục bộ trong hành lang.
  - Khi hành lang bị chặn hoàn toàn (LiDAR bị cản kéo dài `>= 5.0 s` không phải AMR phía trước, hoặc đường Nav2 vòng dài hơn `max(2.2 × direct, direct + 6.0 m)` ra ngoài hành lang), Fleet Adapter tự động áp dụng Open-RMF `limit_lane_speeds(0.02 m/s)` trên đoạn bị chặn (tránh lỗi rò RAM của `close_lanes()` trong `rmf_traffic 2.7.3`) và chỉ replan đúng các robot bị ảnh hưởng (`_trigger_replan_affected`). Khi có robot `FAULT` giữa hành lang, hệ thống cũng tự động bảo vệ đoạn làn đó cho toàn đội.
- **Phân công thông minh đa yếu tố ([`task_engine.py`](../ros2_ws/src/amr_task_manager/amr_task_manager/task_engine.py)):**
  - `select_dispatch_batch()` chấm điểm theo khoảng cách thực trên đồ thị có hướng (không phải Euclidean), giảm quãng đường chạy rỗng (deadhead), dự phòng pin an toàn (`robot → pickup → dropoff → charger + 12%`), ưu tiên đơn + chống starvation, tắc nghẽn hành lang và cân bằng số đơn. Khi có robot pin biên (`26%`) có thể thắng thầu đơn dài không đủ pin, hệ thống bảo vệ bằng award trực tiếp Open-RMF `compose` cho robot đủ điều kiện.
- **Dashboard vận hành AMR ([`App.tsx`](../frontend/src/App.tsx), [`LiveMapCanvas.tsx`](../frontend/src/components/LiveMapCanvas.tsx)):**
  - Giữ nguyên Light Theme, bổ sung đúng các chỉ số vận hành giá trị: `Negotiation`, `Blocker`, `Replans` & lý do replan, `Loaded / Empty Dist` & `Deadhead %`, `Fleet Utilization %`, `Throughput (/hr)`, bảng `Open-RMF Mutex Owners`, `Blocked Corridors` và trạng thái OBB các trạm `INBOUND/SORTING`.

---

## 3. Danh sách File Đã Thay đổi / Tạo mới

| Nhóm | File | Thay đổi chính |
| --- | --- | --- |
| **Route Integrity (P0)** | `ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/route_planner.py` | `build_mission_leg_route_bundle()`, cắt prefix đã đi qua, loại itinerary cũ/sai đích, khử vòng lặp hairpin, tách `rmf_confirmed_xy` / `graph_preview_xy`. |
| **Traffic & Autonomy (P0/P1)** | `ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/fleet_adapter_node.py` | `_set_mission_leg()`, lắng nghe đủ 5 topic itinerary + `/mutex_group_states` + `/fleet/robot_obstacle_status`, `max_delay=8s`, `limit_lane_speeds` phối hợp Open-RMF, `_trigger_replan_affected`, bảo vệ pin biên & làn robot lỗi, `amr_metrics`. |
| **Traffic Graph & Resources** | `ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/traffic_coordinator.py`, `resource_manager.py`, `config/rmf/fleet_config.yaml`, `config/warehouse/warehouse_large_layout.yaml`, `scripts/generate_warehouse_assets.py`, `config/rmf/warehouse*_nav_graph.yaml` | `blocked_edges`, native RMF mutex cho 22 trạm & 9 đoạn hành lang hai chiều, `vicinity=0.62m`, mở rộng OBB Resource Manager cho `INBOUND`/`SORTING`. |
| **Agent & Allocation** | `ros2_ws/src/amr_robot_agent/amr_robot_agent/robot_agent_node.py`, `ros2_ws/src/amr_task_manager/amr_task_manager/task_engine.py` | Xuất trạng thái cản LiDAR thực tế (`/fleet/robot_obstacle_status`), `select_dispatch_batch()` hỗ trợ `amr_intelligent` & `agv_baseline`. |
| **Backend & Dashboard** | `backend/app/main.py`, `frontend/src/types.ts`, `frontend/src/components/LiveMapCanvas.tsx`, `frontend/src/App.tsx` | API fault/lane-block/mode, phân biệt nét RMF Confirmed vs Preview, vẽ blocked corridors, hiển thị đầy đủ chỉ số AMR vận hành. |
| **Tests & Scenarios** | `tests/test_route_and_resources.py`, `scripts/run_phase77_scenarios.py`, `scripts/run_phase77_amr_vs_agv_bench.py`, `scripts/run_phase77_10task_uat.py`, `Makefile` | Thêm 2 suite unit test (`38/38` PASS), 6 kịch bản tái lập (`make scenario-1..6`), benchmark AMR vs AGV, UAT 10 đơn. |

---

## 4. Kết quả Kiểm thử 6 Kịch bản AMR (Gazebo Full Physics, Seed=42)

Bằng chứng gốc: [`benchmarks/results/phase77_scenarios.json`](../benchmarks/results/phase77_scenarios.json) — **Tổng kết: `PASS (6 / 6)`**

| Kịch bản | Kết quả | Thời lượng | Bằng chứng đo thực tế |
| --- | --- | ---: | --- |
| **S1 — Intersection Conflict** | **`PASS`** | `165.1 s` | `2/2` đơn + `robot_03` đi cắt ngang hoàn thành; quan sát **7 native RMF mutex** (`large_wide1_s/m/n`, `station_INBOUND_3/5`, `station_SORTING_D/F`); `3` RMF negotiations; `7` mẫu yield/negotiating; **`0` va chạm Center/OBB**, `0` deadlock, `min_obb_clearance = 0.225 m`, `0` lỗi route. |
| **S2 — Unexpected Obstacle** | **`PASS`** | `170.7 s` | Spawn thùng vật lý `0.50 × 0.50 × 0.85 m` không nằm trong `/map` tại `(23.83, 4.02)` ngay trước `robot_04`; phát hiện thuần LiDAR + Nav2 (`sensor_reaction_detected = true`), khoảng cách an toàn tối thiểu `1.446 m` (`0` va chạm vật cản, `0` va chạm robot), tự tiếp tục và hoàn thành `TASK-0003`. |
| **S3 — Blocked Aisle** | **`PASS`** | `161.6 s` | Spawn rào chắn rộng `2.40 m` chặn kín `Wide Aisle 1` tại `(18.0, 12.0)`; `robot_02` tự phát hiện qua LiDAR + Nav2 costmap (`lidar_triggered_rmf_block = true`), phối hợp Open-RMF đổi tuyến toàn cục qua hành lang song song (`x = 10.47–10.54 m`), tới đúng `CHARGER_5`, `0` lỗi route. |
| **S4 — Intelligent Task Allocation** | **`PASS`** | `172.5 s` | `3/3` đơn (`P1/P2/P4`) hoàn thành; `robot_01` pin biên `26%` được bảo vệ không nhận đơn xuyên kho `INBOUND_6 → SORTING_H` (`low_battery_robot_protected = true`), log `[ALLOC_AUDIT]` ghi rõ deadhead & battery margin từng lựa chọn. |
| **S5 — Charging Contention** | **`PASS`** | `434.5 s` | Yêu cầu sạc đồng thời: `robot_05` (`21%`) -> `CHARGER_7`, `robot_02` -> `CHARGER_3`, `robot_03` -> `CHARGER_5` (`distinct_chargers_allocated = true`, `double_booking_detected = false`); sạc đầy tự nhiên `21% → 95%`, tự rời về `WAIT_*`, chỉ nhả trạm sau khi footprint cách `>= 0.25 m`, kết thúc `8/8` trạm `AVAILABLE`. |
| **S6 — Robot Failure Recovery** | **`PASS`** | `168.3 s` | Tiêm lỗi `FAULT` cho `robot_05` giữa chặng `TO_PICKUP` (`TASK-0007`); hệ thống lập tức bảo vệ vùng/làn bị chiếm (`corridor_zone_protected = true`), tái phân công an toàn sang `robot_02`, **`parcel_record_count = 1`** (không trùng đơn/mất hàng) và hoàn thành `COMPLETED`. |

---

## 5. Bảng Benchmark Công bằng: AMR Intelligent vs AGV Baseline

Bằng chứng gốc: [`benchmarks/results/phase77_amr_vs_agv_bench.json`](../benchmarks/results/phase77_amr_vs_agv_bench.json) (cùng `warehouse_large`, 5 robot Gazebo full physics, seed `42`, cùng 6 đơn hàng + 1 nhiệm vụ vượt hành lang `Wide Aisle 1` đang bị rào chắn vật lý tại `(18.0, 12.0)`, cùng cửa sổ `260 s`, giữ nguyên 100% cơ chế an toàn).

| Chỉ số | AGV Baseline (`agv_baseline`) | AMR Intelligent (`amr_intelligent`) | Chênh lệch / Nhận xét trung thực |
| --- | ---: | ---: | --- |
| **Gazebo RTF** | `0.999` | `0.998` | Tương đương (~1.0 real-time) |
| **Tổng quãng đường di chuyển** | `448.44 m` | **`386.83 m`** | **`-61.61 m` (`-13.7%`)** — AMR di chuyển hiệu quả hơn rõ rệt |
| **Quãng đường chạy rỗng (Deadhead)** | `257.30 m` (`57.4%`) | **`216.19 m` (`55.9%`)** | **`-41.11 m` (`-16.0%` chạy rỗng, `-1.5 pp` tỉ lệ deadhead)** |
| **Phát hiện hành lang bị chặn (cảm biến)** | `0` (bị kẹt trước rào chắn) | **`3` cạnh** (phát hiện sau `25 s`) | AGV không có cơ chế tự phát hiện & đổi tuyến toàn cục |
| **Tổng số lần Replan** | `32` | **`20`** | **`-37.5%`** nhờ replan có chọn lọc (`_trigger_replan_affected`) |
| **Số đơn hoàn thành trong `260 s`** | `5 / 6` (`69.1 /hr`) | `4 / 6` (`55.2 /hr`) | **Báo cáo trung thực (xem phân tích nguyên nhân dưới đây)** |
| **Nhiệm vụ vượt hành lang bị chặn (`260 s`)** | `False` | `False` *(đã `True` ở S3 `161.6 s`)* | Xem phân tích log thực tế dưới đây |
| **Thời gian chờ giao thông** | `0.0 s` | `22.25 s` | AMR chủ động nhường khi đổi tuyến qua hành lang hẹp có tải |
| **Va chạm (Center / OBB) & Deadlock** | `0 / 0` & `0` | `0 / 0` & `0` | An toàn tuyệt đối ở cả hai chế độ |
| **CPU Host / Project & RAM đỉnh** | `43.9% / 40.6%` · `2.75 GB` | **`43.5% / 39.5%`** · `2.78 GB` | Không phát sinh phụ tải CPU đáng kể |
| **Lỗi toàn vẹn tuyến (`route_integrity`)** | `0` | `0` | Toàn vẹn 100% |

> **Giải thích trung thực về việc AMR đạt `4/6` đơn vs AGV `5/6` trong cửa sổ `260 s` này:** Kiểm toán trực tiếp [`benchmarks/logs/phase77_bench_amr_intelligent.log`](../benchmarks/logs/phase77_bench_amr_intelligent.log) cho thấy: ở `t = 25 s`, `robot_03` phát hiện chính xác rào chắn trên `I_X1_W1 <-> I_X2_W1` (`plan=17.8 m vs direct=6.2 m`) và đổi tuyến đúng sang hành lang hẹp phía Tây (`x=10.5`). Tuy nhiên tại `t = 140 s`, khi đi tới `I_X2_W1`, `robot_03` gặp **người đi bộ động (`pedestrian_large_01`)** đứng nhường ở khoảng cách `0.28 m` đúng `5.0 s`, khiến bộ đếm cản tĩnh đánh dấu thêm cạnh `I_X2_NAR <-> I_X2_W1` là bị chặn — làm chậm cả `robot_03` lẫn `TASK-0005` trên đại lộ `Express Ave 2`. Trong khi đó, ở AGV baseline, `robot_03` đứng chết tại rào chắn (không bao giờ tới được `CHARGER_5`) nên không chia sẻ lưu lượng hành lang với 4 robot còn lại. Đây là **giới hạn thực tế đã được ghi nhận rõ** ở Mục 8 (cần bổ sung TTL tự mở lại làn / phân biệt vật cản tạm thời ở phase tối ưu tiếp theo).

---

## 6. Kết quả Nghiệm thu Tổng hợp 10 Đơn hàng E2E

Bằng chứng gốc: [`benchmarks/results/phase77_10task_uat.json`](../benchmarks/results/phase77_10task_uat.json) — **`verdict: "PASS"`**

| Tiêu chí Nghiệm thu | Phase 7.6 (`902a4a3`) | Phase 7.7 (Mới nhất) | Trạng thái |
| --- | --- | --- | --- |
| **10/10 mã đơn duy nhất hoàn thành** | `10 / 10` (`895.0 s`) | **`10 / 10` (`702.3 s`, `-21.5%` thời gian)** | **`PASS`** |
| **Pending / Active sau drain** | `0 / 0` | **`0 / 0`** | **`PASS`** |
| **Phân bổ trên 5 robot** | `r1:3, r2:3, r3:2, r4:2, r5:0` | **`r1:2, r2:3, r3:2, r4:2, r5:1`** (cả 5 robot) | **`PASS`** |
| **Kiểm tra toàn vẹn tuyến (`RMF Planned`)** | `1,484` kiểm tra đuôi | **`1,149 / 1,149` kiểm tra toàn vẹn (0 lỗi, 0 hairpin, 0 stale)** | **`PASS`** |
| **Phân bố nguồn tuyến trung thực** | Chưa tách hiển thị | `rmf_itinerary: 212`, `rmf_itinerary_plus_graph: 659`, `graph_preview: 278` | **`PASS`** |
| **Native Open-RMF Mutexes & Negotiations** | `4/4` neg (chỉ 3 mutex hẹp) | **`18` mutex hoạt động** (`wide2` + 15 trạm), `2/2` neg, `184` itineraries, `10/10` bids | **`PASS`** |
| **Va chạm (Center / OBB) & Deadlock** | `0 / 0` · `0` deadlock | **`0 / 0` · `0` deadlock · `0` no-progress · `0` livelock · `0` nav_detour** | **`PASS`** |
| **Khoảng cách an toàn OBB tối thiểu** | `0.104 m` (`2` near-miss) | **`0.235 m` (`+126%` biên an toàn, `1` near-miss)** | **`PASS`** |
| **Hồi quy Trạm sạc & Ô chờ Phase 7.4** | `8/8` AVAILABLE, `0` vi phạm | **`8/8` AVAILABLE, `0` vi phạm, `0` `UNKNOWN` IDLE** | **`PASS`** |
| **Hiệu năng ThinkPad P15 Gen 2 (RTF / CPU / RAM / GPU)** | `RTF 1.000`, Proj CPU `~41%`, RAM `3.30 GB` | **`RTF 1.000`, Host `41.1%`, Proj `38.8%` (`0` false drop/spike), RAM `2.83 GB`, GPU `3.6%`** | **`PASS`** |

---

## 7. Kiểm chứng Trực tiếp Dashboard (`http://127.0.0.1:15173`)

Kiểm chứng trên trình duyệt thật (Industrial Light Theme):
- **Overview & Live Map:** Giữ đúng 2 nút bật/tắt (`RMF Planned` ON, `Nav2 Path` OFF, không có Actual Trail), legend hiển thị rõ `RMF Confirmed` vs `Preview` vs `Nav2 Path`, Inspector hiển thị đủ `Negotiation`, `Blocker`, `Replans`, `Loaded / Empty`, `Utilization`.
- **Traffic Management:** Hiển thị `Open-RMF Mutex Owners (Bays & Aisles)`, `Blocked Corridors & Safety Zones`, và bảng `Inbound & Sorting Bay Physical Occupancy`.
- **Analytics:** Hiển thị đủ 5 thẻ KPI AMR (`Throughput`, `Avg Completion`, `Loaded / Empty Dist`, `Fleet Utilization`, `Total Waiting Time`) cùng đồ thị `System Resources` 1 Hz.
- **Console / Network Errors:** `0` lỗi.

---

## 8. Các Hạn chế Còn Tồn tại (Trung thực)

1. **Phân biệt vật cản động tạm thời (người đi bộ đứng nhường `>= 5 s`) với rào chắn hành lang vĩnh viễn:** Hiện bộ phát hiện cản LiDAR (`front_blocked_s >= 5.0 s`) chỉ loại trừ các AMR khác trong tầm `2.1 m`, chưa có TTL tự mở lại làn (ví dụ sau `60 s` tự gỡ `limit_lane_speeds` để kiểm tra lại hành lang) nên một người đi bộ đứng lâu tại giao lộ có thể kích hoạt tránh làn tạm thời.
2. **Ràng buộc `rmf_traffic 2.7.3` `close_lanes()`:** Tiếp tục tránh gọi `close_lanes()` động do lỗi rò bộ nhớ thượng nguồn; sử dụng `limit_lane_speeds(0.02 m/s)` đã chứng minh giữ RAM phẳng **`2.78–2.83 GB`** và kích hoạt đổi tuyến song song thành công trong Scenario 3.
3. **Phạm vi dự án:** Giữ chuẩn 5 robot vận hành + 1 robot debug trên `warehouse_large` (`36 × 24 m`), chưa triển khai phần cứng thật Raspberry Pi (Phases 8–9), không ảnh hưởng `airport_guide_*`.

---

## 9. Lệnh Copy-Paste Chạy Lại Từng Kịch bản & Nghiệm thu

```bash
# 1. Build & chạy toàn bộ 38 unit tests (28 pytest + 10 Node TS)
make build-ros && make build-frontend && make test

# 2. Chạy từng kịch bản AMR (Gazebo full physics, warehouse_large 36x24m, seed=42)
make scenario-1   # Intersection Conflict (Native RMF mutex + negotiation)
make scenario-2   # Unexpected Obstacle (Unmapped crate, 100% LiDAR + Nav2)
make scenario-3   # Blocked Aisle (Full barricade -> sensor-driven Open-RMF global reroute)
make scenario-4   # Intelligent Task Allocation (Multi-factor + battery margin guard)
make scenario-5   # Charging Contention (Concurrent requests + footprint vacate)
make scenario-6   # Robot Failure Recovery (FAULT injection + corridor lock + reassignment)

# Hoặc chạy toàn bộ 6 kịch bản:
make scenarios-all

# 3. Chạy benchmark so sánh công bằng AMR Intelligent vs AGV Baseline:
make bench-amr-vs-agv

# 4. Chạy bài nghiệm thu tổng hợp 10 đơn hàng E2E:
python3 scripts/run_phase77_10task_uat.py

# 5. Chạy vận hành 5 robot thông thường + mở Gazebo GUI khi cần:
make demo-5-gpu
make gazebo-gui        # Mở GUI quen thuộc (không restart simulation)
make gazebo-gui-stop   # Đóng riêng GUI, mô phỏng vẫn chạy
```
