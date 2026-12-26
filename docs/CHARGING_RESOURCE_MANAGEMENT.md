# Kiến trúc Quản lý Tài nguyên Trạm Sạc & Ô Chờ — `warehouse_amr_system` (Phase 7.4)

Tài liệu này mô tả thiết kế kỹ thuật của **`StationResourceManager`** (`ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/resource_manager.py`) — nguồn chân lý duy nhất (Single Source of Truth) cho toàn bộ trạm sạc (`CHARGER_1..8`) và ô chờ (`WAIT_1..12`) trong `warehouse_amr_system`.

---

## 1. Bối cảnh & Bài toán

Tại baseline Phase 7.3 (`94f5eee`), quản lý trạm sạc dựa trên một bảng ánh xạ đơn giản `charger_occupants: dict[str, str]`:
- Trạm sạc bị xóa khỏi `charger_occupants` **ngay khi pin đạt 95%**, trong khi robot vẫn đứng vật lý tại trạm.
- `_maybe_vacate_idle_robots()` không bao gồm `charger_stations`, khiến robot đã sạc đầy đứng lâu tại trạm sạc.
- `_allocate_free_charger()` chỉ kiểm tra `charger_occupants` theo khoảng cách Euclidean -> phân công nhầm robot thứ hai tới đúng trạm đang có robot đứng vật lý (`robot_02 -> CHARGER_8` khi `robot_05` đứng `IDLE@CHARGER_8` trong `phase73_20task_uat.json`).
- Phân bổ ô chờ `WAIT_*` có nhánh fallback về toàn bộ `self.waiting_stations` khi hết ô trống.
- Lệnh thủ công `send_to_charger` chưa hoàn toàn idempotent và hủy tác vụ cũ trước khi xác minh có trạm trống.

---

## 2. Mô hình Dữ liệu & Máy Trạng thái 6 Trạng thái

`StationResourceManager` tách biệt hoàn toàn **3 lớp trạng thái độc lập** cho từng trạm (`StationResource`):

1. **Logical Reservation (`reserved_by`, `mission_id`, `reservation_time`):** Quyền sở hữu logic được cấp atomic cho một robot kèm mã phiên độc nhất (`chg-XXXXX` / `wait-XXXXX`).
2. **Physical Occupancy (`occupied_by`):** Chiếm dụng vật lý được tính trực tiếp ở 4 Hz từ pose + yaw + hình học footprint OBB (`0.42 m × 0.36 m`).
3. **Operational Status (`status`):**
   - `AVAILABLE`: Không có reservation, không có robot chiếm dụng vật lý, không có robot đang di chuyển tới, không `VACATING`, không `BLOCKED` và có đường đi hợp lệ trên navigation graph.
   - `RESERVED`: Đã cấp quyền logic cho một robot đang trên đường tới trạm (chưa vào vùng docking).
   - `CHARGING`: Robot đang đỗ vật lý trong trạm sạc và `is_charging == True`.
   - `OCCUPIED`: Robot đang đỗ vật lý trong trạm (chưa sạc hoặc đang chờ tại ô `WAIT_*`).
   - `VACATING`: Robot đã sạc đầy (hoặc đang rời trạm), **chưa được phép trở về `AVAILABLE`** cho tới khi toàn bộ footprint thoát khỏi vùng docking kèm khoảng hở an toàn.
   - `BLOCKED`: Trạm bị khóa thủ công, mất liên thông đồ thị, hoặc đang bị chiếm dụng vật lý bởi robot mất kết nối / `FAULT` / `SAFE_STOP` (**tuyệt đối không giải phóng về `AVAILABLE`** cho tới khi xác nhận an toàn và trống).

---

## 3. Kiểm tra Chiếm dụng Vật lý theo 2D OBB Footprint & Hysteresis

Sử dụng định lý trục phân tách 2D (**Separating Axis Theorem — SAT**) giữa thân robot (`half_l = 0.21 m`, `half_w = 0.18 m`) và vùng pad trạm (`0.70 m × 0.70 m`, `half = 0.35 m`):

- **Ngưỡng vào vùng chiếm dụng (`ENTER_OBB_GAP_M = 0.15 m`):** Khi khoảng hở SAT `<= 0.15 m` (~`0.71 m` tâm-tới-tâm), trạm chuyển `occupied_by = robot_id`.
- **Ngưỡng thoát vùng an toàn (`EXIT_OBB_GAP_M = 0.25 m`):** Khi robot đang ở trạng thái chiếm dụng / `VACATING`, trạm chỉ giải phóng `occupied_by` và chuyển `AVAILABLE` khi khoảng hở SAT `>= 0.25 m` (~`0.81 m` tâm-tới-tâm).
- **Ý nghĩa hình học trên `warehouse_large`:** Hành lang chính cách tâm trạm `1.50 m` (`gap ≈ 0.94 m >> 0.25 m`) và các trạm kế cận cách nhau `>= 2.00 m` (`gap ≈ 1.44 m`), đảm bảo robot đi ngang hành lang không bao giờ gây chiếm dụng giả, đồng thời không giải phóng sớm khi đuôi robot vẫn còn trong vùng docking.

---

## 4. Thuật toán Phân công Atomic & Hàng đợi Sạc Chống Starvation

### 4.1. Phân công Trạm Sạc (`allocate_charger`)
Chạy trong khóa `FleetAdapterNode._lock` (atomic):
1. Nếu `robot_id` đã sở hữu reservation hợp lệ hoặc đang đỗ vật lý tại một trạm chưa ai đặt trước -> tái sử dụng (idempotent).
2. Lọc các trạm thỏa mãn nghiêm ngặt `is_bay_truly_available()` (`status == AVAILABLE`, không reservation, không physical occupant, không có robot nào đang nhắm tới `target_wp`/`nav_dest_name`).
3. Tính **chi phí tuyến đường có hướng** trên navigation graph (`TrafficCoordinator.plan_route()` + `route_distance()`, tôn trọng hành lang một chiều và vùng cấm) thay vì khoảng cách Euclidean.
4. Gán atomic `reserved_by = robot_id`, `mission_id = token`, `status = RESERVED` **trước khi** gửi lệnh `compose` tới Open-RMF.

### 4.2. Hàng đợi Sạc Ưu tiên (`charging_queue`)
Khi toàn bộ trạm sạc đều bận/blocked:
- Không gửi navigation goal tới trạm đang có robot.
- Đưa robot vào `charging_queue` (sắp xếp theo dải pin: `<= 15%` khẩn cấp -> `<= 25%` pin thấp / chờ `>= 180 s` -> yêu cầu thường; kết hợp làm già `-0.5%` mỗi `30 s` chờ để chống starvation).
- Loại trừ robot pin thấp khỏi đấu thầu tác vụ vận chuyển qua Open-RMF `Commission`.
- Nếu robot đang chờ sạc đứng chắn trạm `INBOUND_*`/`SORTING_*`, tự động điều phối về ô `WAIT_*` trống trong lúc đợi.
- Hiển thị mã chẩn đoán `WAITING_FOR_CHARGER` (hoặc `CHARGER_BLOCKED` nếu tất cả trạm bị khóa).
- Ngay khi một trạm chuyển sang `AVAILABLE`, hệ thống tự động cấp trạm cho robot đứng đầu hàng đợi.

### 4.3. Quản lý Ô Chờ (`allocate_wait_bay`)
- Dùng chung mô hình `StationResource` + kiểm tra OBB vật lý + chi phí đồ thị có hướng.
- **Loại bỏ hoàn toàn fallback** sang danh sách tất cả ô `WAIT_*` khi hết ô trống: trả về `(None, "")`, bật chẩn đoán `WAITING_FOR_FREE_WAIT_BAY`, giữ robot an toàn và tự thử lại ở các chu kỳ sau khi có ô trống.

---

## 5. Quy trình Sau Sạc Đầy & Gia cố Bất đồng bộ

1. **Kết thúc sạc (`_finish_charging_cycle`):**
   - Dùng chung cho cả direct charging (`perform_action: charge`) và native RMF fallback.
   - Đánh dấu tác vụ sạc `COMPLETED`, dừng sạc (`idle`), gọi `mark_charger_vacating()` giữ trạng thái `VACATING` (tuyệt đối không đặt `AVAILABLE`!).
   - Bật lại Open-RMF `Commission` (`accept_dispatched_tasks = True`).
   - Nếu có đơn hàng chờ hợp lệ, Open-RMF có thể giao đơn ngay để robot đi thẳng ra trạm lấy hàng; nếu không (sau `2.5 s` grace hoặc **ngay lập tức `0.0 s`** nếu đang có robot đợi trong `charging_queue`), `_maybe_vacate_idle_robots()` tự động đưa robot về ô `WAIT_*` trống.
2. **Bảo vệ Callback cũ bằng `mission_id` Token:** Mọi callback bất đồng bộ từ lệnh sạc trước (`_on_direct_resp`, hủy, lỗi) phải khớp `mission_id` hiện tại mới được phép thu hồi reservation — ngăn chặn hoàn toàn lỗi callback cũ xóa nhầm reservation của nhiệm vụ mới.
3. **Gia cố `send_to_charger`:**
   - Idempotent hoàn toàn (bấm nhiều lần không sinh tác vụ sạc trùng).
   - Từ chối nếu robot đang mang hàng (`has_payload`) hoặc không khả dụng.
   - **Kiểm tra và đặt chỗ trạm trống TRƯỚC** khi preempt tác vụ `TO_PICKUP`; chờ RMF cancel ACK (hoặc xác minh inactive) trước khi requeue đơn cũ và phát lệnh sạc.
   - Giới hạn thử lại điều hướng sạc tối đa `2` trạm khác nhau -> nếu vẫn thất bại chuyển `CHARGER_NAVIGATION_FAILED`, không lặp vô hạn.
4. **Sửa lỗi SIGSEGV Open-RMF (`exit code -11`):** Thay thế toàn bộ lời gọi `unstable_decommission()`, `unstable_declare_holding()` và `RobotUpdateHandle.kill_task()/cancel_task()` (gây crash pybind11 trong `rmf_fleet_adapter_python 2.7.3` khi hủy `action_exec` đang chạy) bằng API ổn định `set_commission()` và hủy qua ROS 2 `/task_api_requests` (`cancel_task_request`).
