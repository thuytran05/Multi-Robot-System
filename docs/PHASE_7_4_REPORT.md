# Báo cáo Nghiệm thu Phase 7.4 — Quản lý Tài nguyên Trạm Sạc & Ô Chờ (`warehouse_amr_system`)

- **Repository:** `https://github.com/thuytran05/Multi-Robot-System` (nhánh `main`)
- **Baseline:** Phase 7.3 (`94f5eee`)
- **Phạm vi kiểm thử chuẩn:** 5 robot Gazebo Harmonic full physics (`standard_5_charge_test.yaml` riêng cho tăng tốc pin kiểm thử; `standard_5.yaml` giữ nguyên `1.0×` vật lý) trên kho lớn `warehouse_large` (`36 m × 24 m`), NVIDIA GPU Headless EGL, Native Open-RMF; quy mô E2E chuẩn **10 đơn hàng với ID duy nhất** (theo cập nhật yêu cầu kiểm thử Phase 7.4).
- **Trạng thái nghiệm thu tổng thể Phase 7.4:** **`PASS`**

---

## 1. Điều tra Nguyên nhân Gốc (Bao gồm `phase73_20task_uat.json`)

Đối chiếu mã nguồn tại baseline `94f5eee` ([fleet_adapter_node.py](../ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/fleet_adapter_node.py)) và hiện tượng thực tế người dùng phát hiện (cũng xuất hiện ở cuối `benchmarks/results/phase73_20task_uat.json`: `robot_02: NAVIGATING@CHARGER_8(RMF_NEGOTIATION)` trong khi `robot_05: IDLE@CHARGER_8(RMF_NEGOTIATION)`):

1. **Giải phóng trạm quá sớm (trước khi robot rời vùng docking):** `_check_battery_and_charging()` (dòng 920) và `_sync_rmf_and_execute()` (dòng 1596) xóa `robot_05` khỏi `charger_occupants` ngay khi pin đạt `95%`, trong khi `robot_05` vẫn đứng vật lý tại `CHARGER_8`.
2. **Không tự động rời trạm sạc sau sạc đầy:** `_maybe_vacate_idle_robots()` (dòng 1206) chỉ gồm `sorting_stations | inbound_stations`, bỏ sót `charger_stations` -> `robot_05` tiếp tục đứng `IDLE@CHARGER_8`.
3. **Phân công trạm không kiểm tra chiếm dụng vật lý:** `_allocate_free_charger()` (dòng 721–735) chỉ tra `charger_occupants` theo khoảng cách Euclidean -> chọn đúng `CHARGER_8` cho `robot_02`, khiến `robot_02` lao vào trạm đang bị `robot_05` chắn và rơi vào vòng `RMF_NEGOTIATION` kéo dài.
4. **Rủi ro trùng ô chờ & lệnh sạc thủ công chưa an toàn:** Dòng 1275 fallback về toàn bộ `waiting_stations` khi hết ô trống; `send_to_charger` preempt đơn trước khi kiểm tra có trạm trống và chưa idempotent; nhánh native RMF retreat có thể ghi đè owner trạm sạc.
5. **Phát hiện bổ sung trong quá trình chạy Test 6b thực tế trên Gazebo:** Gọi `stop_robot` khi robot đang thực hiện `perform_action(charge)` kích hoạt `unstable_decommission()` + `unstable_declare_holding()` + `RobotUpdateHandle.kill_task()` gây **SIGSEGV (`exit code -11`)** trong pybind11 của `rmf_fleet_adapter_python 2.7.3`.

---

## 2. Giải pháp Đã Triển khai

Chi tiết kiến trúc xem [docs/CHARGING_RESOURCE_MANAGEMENT.md](./CHARGING_RESOURCE_MANAGEMENT.md). Tóm tắt các thay đổi chính:

- **Module mới [`resource_manager.py`](../ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/resource_manager.py):**
  - `StationResourceManager` hợp nhất cho 8 trạm sạc và 12 ô chờ: tách biệt `reserved_by` (logic), `occupied_by` (2D OBB SAT footprint với hysteresis `0.15 m` vào / `0.25 m` thoát), và 6 trạng thái `AVAILABLE / RESERVED / OCCUPIED / CHARGING / VACATING / BLOCKED`.
  - Phân công atomic dùng chi phí tuyến đường có hướng trên navigation graph (`TrafficCoordinator.plan_route`), loại bỏ hoàn toàn fallback chọn ô `WAIT_*` đang bận.
  - Hàng đợi sạc `charging_queue` ưu tiên pin thấp + chống starvation; bảo vệ callback cũ bằng `mission_id` token; từ chối native RMF claim ghi đè owner khác.
- **Tích hợp & gia cố [`fleet_adapter_node.py`](../ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/fleet_adapter_node.py) & [`robot_agent_node.py`](../ros2_ws/src/amr_robot_agent/amr_robot_agent/robot_agent_node.py):**
  - Sau sạc đầy chuyển trạm sang `VACATING`, chỉ chuyển `AVAILABLE` khi `reconcile()` xác nhận footprint đã thoát `>= 0.25 m`.
  - Bổ sung `charger_stations` vào `_maybe_vacate_idle_robots()` (vacate ngay `0 s` nếu có robot đợi trong `charging_queue`, hoặc sau `2.5 s` grace nếu không có đơn mới).
  - Gia cố `send_to_charger` idempotent, kiểm tra trạm trống trước khi preempt, đợi RMF cancel ACK, giới hạn retry điều hướng sạc tối đa 2 trạm (`CHARGER_NAVIGATION_FAILED`), và bổ sung 8 mã `idle_reason` mới (`WAITING_FOR_CHARGER`, `MOVING_TO_CHARGER`, `CHARGING`, `CHARGE_COMPLETE`, `VACATING_CHARGER`, `WAITING_FOR_FREE_WAIT_BAY`, `CHARGER_BLOCKED`, `CHARGER_NAVIGATION_FAILED`).
  - Vá triệt để **SIGSEGV `-11`** khi `stop_robot` bằng cách dùng `set_commission()` + `/task_api_requests` `cancel_task_request`; đồng thời tắt `is_charging = False` trong `robot_agent_node._activate_software_stop()` và dọn `vertex_locks` sau khi resume trong `traffic_coordinator.py`.
  - Siết nhẹ biên độ an toàn giao thông: Open-RMF `vicinity: 0.42 -> 0.50 m` (`config/rmf/fleet_config.yaml`) và Nav2 `local_costmap.inflation_radius: 0.36 -> 0.42 m` (`nav2_params_template.yaml`).
- **Backend & Dashboard (`backend/app/{main,ros_bridge}.py`, `frontend/src/{types.ts,App.tsx,components/LiveMapCanvas.tsx}`):**
  - Xuất đầy đủ `chargers` (6 trạng thái + `reserved_by` + `occupied_by` + `mission_id` + `blocked_reason`), `waiting_bays`, `charging_queue`.
  - Hiển thị màu trạng thái trực tiếp trên pad trạm sạc và tooltip hover trên Live Map (**giữ nguyên 2 lớp đường RMF Planned / Nav2 Path sạch sẽ của Phase 7.3**); nâng cấp trang Charging Management với đầy đủ 6 badge màu, hàng đợi sạc và lưới trạng thái 12 ô `WAIT_*`.

---

## 3. Kết quả Kiểm thử Tự động (`make test`)

- **Kết quả:** **`28 / 28 PASS`** (`20 / 20` Python pytest trong `1.07 s` + `8 / 8` Node TypeScript tests trong `103 ms`).
- Suite mới [`tests/test_resource_manager.py`](../tests/test_resource_manager.py) (**6 / 6 PASS**): tái hiện lỗi `robot_05@CHARGER_8` vs `robot_02`, hysteresis thoát footprint `0.25 m`, 5 yêu cầu sạc đồng thời atomic không double-booking, hàng đợi sạc ưu tiên + chống starvation khi tất cả trạm bận, hết ô `WAIT_*` không fallback, và bảo vệ stale callback token / faulted bay `BLOCKED` / native RMF claim.

---

## 4. Kết quả Kiểm thử Thực tế trên 5 Robot Gazebo GPU (`warehouse_large` 36 × 24 m)

- **Script kiểm thử:** [`scripts/run_phase74_charging_uat.py`](../scripts/run_phase74_charging_uat.py)
- **File bằng chứng gốc:** [`benchmarks/results/phase74_charging_uat.json`](../benchmarks/results/phase74_charging_uat.json) (**`verdict: PASS`**)
- **Kiểm tra TF (`validate_tf.py`):** **`PASS`** (15 single-owner TF publishers cho 5 robot).

### 4.1. Bộ Kiểm thử Tập trung (Focused Tests 1–6)

| Kịch bản | Trạng thái | Bằng chứng thực đo trong Gazebo |
| --- | --- | --- |
| **Test 6a — Idempotent `send_to_charger`** | **`PASS`** | Bấm 3× liên tiếp cho `robot_05` -> chỉ tạo **1** tác vụ `CHG-0001` tại `CHARGER_7`; 2 lần sau trả `"robot_05 is already heading to CHARGER_7 (CHG-0001)"`. |
| **Test 6b — Software Stop khi đang sạc** | **`PASS`** | Dừng `robot_05` khi đang sạc tại `CHARGER_7`: không còn crash SIGSEGV; `CHARGER_7` chuyển ngay sang **`BLOCKED` (`occupied_by=robot_05`)**, không bao giờ báo `AVAILABLE`. |
| **Test 1 — Đúng lỗi thực tế người dùng gặp** | **`PASS`** | Ngay khi `robot_05` sạc đầy tại `CHARGER_7` (`status=VACATING`, vẫn đứng vật lý trong trạm), gửi manual `Send to Charger` cho `robot_02` -> **`robot_02` được cấp `CHARGER_3`** (`!= CHARGER_7`). |
| **Test 2 — Post-charge vacate & giải phóng theo footprint** | **`PASS`** | Auto WMS OFF: `robot_05` tự động rời `CHARGER_7` về **`WAIT_12`**; `CHARGER_7` chỉ chuyển `AVAILABLE` sau khi `robot_05` ra xa **`1.20 m`** (vượt ngưỡng OBB `>= 0.25 m`). |
| **Test 3 — Yêu cầu sạc đồng thời** | **`PASS`** | Gửi sạc đồng thời cho `robot_01` & `robot_03` -> cấp 2 trạm khác nhau (`robot_01 -> CHARGER_1`, `robot_03 -> CHARGER_5`), 0 double-booking. |
| **Test 4 — Toàn bộ trạm sạc bận & tự cấp khi có trạm trống** | **`PASS`** | Khóa toàn bộ trạm còn lại -> `send_to_charger(robot_04)` trả trung thực `success=false` (`queued=true`, `WAITING_FOR_CHARGER`); mở khóa `CHARGER_2` -> tự động phân công `robot_04 -> CHARGER_2`. |
| **Test 5 — Toàn bộ ô WAIT bị khóa** | **`PASS`** | Khóa toàn bộ 10 ô `WAIT_*` khả dụng -> `0` vi phạm invariant, không robot nào đi vào ô đang bận/bị khóa. |

### 4.2. Bài Nghiệm thu Cuối E2E 10 Đơn Hàng (`e2e_10task_uat: PASS`)

| Chỉ tiêu nghiệm thu | Điều kiện PASS | Kết quả đo thực tế | Trạng thái |
| --- | --- | --- | --- |
| Hoàn thành tập 10 mã đơn duy nhất (`P74-UAT-01..10`) | Chính xác `10 / 10` | **`10 / 10`** (`100.0%`), `exact_failed_ids=[]`, `exact_missing_ids=[]` | **`PASS`** |
| Hàng đợi sau khi drain (Auto WMS OFF) | `pending=0`, `active=0` | **`final_pending_tasks = 0`**, **`final_active_tasks = 0`** | **`PASS`** |
| Chu kỳ sạc tự động + sạc thủ công trong UAT | Cả hai hoàn tất & tự rời trạm | `robot_05` (auto `21% -> 95%` tại `CHARGER_7`) hoàn tất & rời trạm; `robot_02` (manual tại `CHARGER_7` sau khi `CHARGER_7` giải phóng sạch) hoàn tất & rời trạm | **`PASS`** |
| Vi phạm tài nguyên (double-booking / false AVAILABLE / leak) | `0` | **`invariant_violations = []`** (`0` suốt 17 phút chạy) | **`PASS`** |
| Trạng thái cuối toàn bộ trạm sạc & robot | 8/8 `AVAILABLE`, 0 robot kẹt dock | **`8 / 8` `CHARGER_1..8 = AVAILABLE`**, **`0`** robot kẹt tại `SORTING_*` hoặc `CHARGER_*` | **`PASS`** |
| Chẩn đoán trạng thái (`unknown_idle_events`) | `0` | **`0`** (`CHARGING: 228`, `MOVING_TO_CHARGER: 114`, `CHARGE_COMPLETE: 3`, `VACATING_CHARGER: 7`, `MOVING_TO_WAITING_BAY: 274`, `NO_ELIGIBLE_TASK: 398`) | **`PASS`** |
| An toàn giao thông & Native Open-RMF | `0` va chạm / deadlock / livelock | **`collision_count = 0`**, **`obb_collision_count = 0`**, **`deadlock_count = 0`**, **`no_progress_count = 0`**, **`livelock_count = 0`**, `min_obb_clearance = 0.094 m`, `near_miss = 1`; **`RTF = 1.000`** (`688.2 s / 688.5 s`), `266` RMF itineraries, **`6 / 6` negotiations** | **`PASS`** |

---

## 5. Xác minh Trực quan Dashboard trên Trình duyệt Thực tế

- **Ảnh bằng chứng:** [`benchmarks/results/dashboard_phase74_charging.png`](../benchmarks/results/dashboard_phase74_charging.png)
- **Kết quả kiểm tra trực tiếp `http://127.0.0.1:15173`:**
  - **Trang Charging Management:** Hiển thị đủ 8 trạm sạc với đúng trạng thái thực (`CHARGER_7 = CHARGING`, `Reserved: robot_05`, `Physical Occupant: robot_05`; `CHARGER_1..6 = AVAILABLE`) và lưới 12 ô `WAIT_1..12` (`WAIT_9..12 = OCCUPIED`).
  - **Bấm `Charge` cho `robot_02` trên giao diện:** Toast hiển thị `"Sending robot_02 to CHARGER_8"`, `CHARGER_8` chuyển `RESERVED (Reserved: robot_02)` (tránh hoàn toàn `CHARGER_7`), `WAIT_11` chuyển `VACATING`.
  - **Trang Live Map:** Giữ nguyên thiết kế 2 lớp đường sạch sẽ (RMF Planned nét đứt ON, Nav2 Path OFF, không Actual Trail, không đường debug nhiễu), hiển thị rõ pad `CHARGER_7` màu vàng (`CHARGING`) và `CHARGER_8` màu xanh dương (`RESERVED`) cùng tuyến RMF của `robot_02` tới `CHARGER_8`; **0 lỗi console / 0 lỗi HTTP**.
  - *Ghi nhận trung thực về FPS trong phiên headless browser:* Phiên kiểm thử trình duyệt headless chạy song song Gazebo đo `8–31 FPS` (chạm `>= 45 FPS` thoáng qua) với `9.6–9.9 Hz` WebSocket do trình duyệt headless render software song song mô phỏng; ở trình duyệt desktop có tăng tốc phần cứng đã đo `60 FPS` tại Phase 7.3.

---

## 6. Lệnh Kiểm thử & Vận hành (Copy-Paste)

```bash
# Build & chạy toàn bộ unit test (20 Python + 8 TypeScript = 28 tests)
make build-ros && make build-frontend && make test

# Chạy 5 robot Gazebo GPU GUI trên warehouse_large (36m x 24m)
make demo-5-gui

# Chạy 5 robot Gazebo GPU Headless
make demo-5-gpu

# Chạy lại bộ kiểm thử tập trung + E2E 10 đơn hàng Phase 7.4
python3 scripts/run_phase74_charging_uat.py

# Dừng sạch mô phỏng (không ảnh hưởng airport_guide_*)
make stop-sim
```
