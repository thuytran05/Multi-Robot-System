# Báo cáo Kiểm toán Tích hợp Open-RMF — `warehouse_amr_system`

## 1. Kết luận Kiểm toán Độc lập (Baseline `29b3955` vs Hardened Phase 7.1)

Cuộc kiểm toán thực nghiệm trên commit `29b3955` (trước Phase 7.1) chứng minh rằng **không thể coi node ROS 2 đang chạy (`ros2 node list`) là bằng chứng tích hợp Open-RMF hoàn chỉnh**. Ở baseline `29b3955`, hệ thống chỉ chạy ở mức **tích hợp hình thức ("Theater Integration")**. Trong Phase 7.1, kiến trúc đã được **hợp nhất và chuyển sang sử dụng Open-RMF gốc (native `EasyFullControl` + `rmf_traffic_schedule` + `rmf_traffic_blockade` + `mutex_group_supervisor` + `rmf_task_dispatcher`)**.

### 1.1. Bảng Đối chiếu Thành phần Open-RMF (Trước và Sau Phase 7.1)

| Thành phần Open-RMF (`ROS 2 Jazzy 2.7.3`) | Trạng thái Baseline (`29b3955`) | Trạng thái Sau Phase 7.1 (`ed1b444+`) | Bằng chứng thực nghiệm |
| --- | --- | --- | --- |
| `rmf_traffic_schedule` (`/rmf_traffic_schedule_primary`) | Khởi chạy nhưng **rỗng (`participants: []`)** — không điều phối | **Hoạt động thực sự:** đăng ký đủ N robot (`id: 0..N-1`), nhận itinerary & chạy traffic negotiation | `/rmf_traffic/participants` đủ 5–20 robot; `724` bản tin `/rmf_traffic/itinerary_set` và `485/493` phiên thương lượng kết luận trong soak 30 phút |
| `rmf_traffic_blockade` (`/rmf_traffic_blockade`) | Khởi chạy nhưng **không được dùng** | **Hoạt động** kết nối với `EasyFullControl` & `rmf_traffic_schedule` | Khởi chạy đồng bộ `use_sim_time`, 35 MiB RSS ổn định |
| `mutex_group_supervisor` (`/rmf_mutex_group_supervisor`) | **Không được khởi chạy** | **Hoạt động thực sự:** cấp/thu hồi khóa mutex hành lang hẹp (`narrow_aisle_south`, `narrow_aisle_north`, `large_narrow_*`) | Log: `Waiting to lock mutex groups [narrow_aisle_north]` -> `Finished locking mutexes [narrow_aisle_north] for [warehouse_amr_fleet/robot_01]` |
| `rmf_task_dispatcher` (`/rmf_task_dispatcher`) | Khởi chạy nhưng **không nhận bất kỳ đơn nào** | **Hoạt động thực sự:** nhận `ApiRequest` trên `/task_api_requests`, phát `/rmf_task/bid_notice`, chấm thầu `/rmf_task/bid_response`, trao đơn `/rmf_task/dispatch_request` | Log: `Add Task [compose.dispatch-0] to a bidding queue` -> `Bid for task_id [compose.dispatch-0] awarded to fleet [warehouse_amr_fleet]` |
| `rmf_adapter.EasyFullControl` (`amr_rmf_easy_adapter`) | **Chưa khởi tạo** (chỉ `import rmf_adapter # noqa: F401`!) | **Hoạt động thực sự:** nạp `fleet_config.yaml` + `*_nav_graph.yaml`, quản lý toàn bộ robot, gọi callback `navigate` / `stop` / `action_executor` | `/api/health`: `easy_full_control_active: true`, `participants_count: 5`, `tasks_dispatched: 8`, `bids_received: 8` |
| `/fleet_states` (`rmf_fleet_msgs/FleetState`) | Tự tạo thủ công trong Python timer | Do `EasyFullControl` phát chuẩn Open-RMF kèm telemetry hợp nhất | Xác nhận trên live ROS 2 graph |

---

## 2. Bằng chứng Kiểm toán Baseline (`29b3955`)

### 2.1. Bằng chứng mã nguồn baseline
- `ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/fleet_adapter_node.py:174-187`:
  ```python
  def _init_rmf_bridge(self) -> None:
      import rmf_adapter  # noqa: F401
      self.rmf_adapter_active = (
          self.rmf_fleet_cfg_path.exists() and self.rmf_nav_graph_path.exists()
      )
  ```
- `config/rmf/fleet_config.yaml` và `config/rmf/warehouse_nav_graph.yaml` không hề được parse.
- Toàn bộ định tuyến Dijkstra, khóa đỉnh (`vertex_locks`), khóa mutex (`mutex_owners`) do `TrafficCoordinator` tự thực hiện; toàn bộ chấm điểm chọn robot do `TaskEngine.select_best_robot()` tự thực hiện — **trùng lặp 100% và bỏ qua hoàn toàn Open-RMF**.

### 2.2. Bằng chứng thực nghiệm live trên baseline `dev_1`
```text
$ ros2 topic echo /rmf_traffic/participants --once
participants: []

$ ros2 node info /amr_fleet_adapter
  Subscribers: /clock, /fleet/robot_telemetry, /wms/orders
  Publishers:  /fleet/heartbeat, /fleet/safety_stop, /fleet/state_json,
               /fleet/traffic_state, /fleet_states, /robot_01/agent_command, /wms/config
  Service Clients: (trống — không gọi /rmf_traffic/register_participant)
```

---

## 3. Kiến trúc Hợp nhất Sau Phase 7.1 (Single Authority = Open-RMF)

Để loại bỏ xung đột giữa `TrafficCoordinator` / `TaskEngine` tự viết với Open-RMF, Phase 7.1 phân định rạch ròi trách nhiệm theo nguyên tắc **một thẩm quyền duy nhất (Single Authority)**:

1. **Tầng Open-RMF Core (Thẩm quyền duy nhất về Routing, Traffic Schedule, Mutex, Negotiation & Task Dispatch):**
   - `rmf_adapter.Adapter.make("amr_rmf_easy_adapter")` với `adapter.node.use_sim_time()` khi `sim_engine:=gazebo`.
   - `easy.FleetConfiguration.from_config_files(rmf_fleet_config, rmf_nav_graph)` nạp trực tiếp đồ thị điều hướng sinh từ single-source-of-truth (`warehouse_nav_graph.yaml` hoặc `warehouse_large_nav_graph.yaml`).
   - Đăng ký từng robot bằng `easy_fleet.add_robot(rid, RobotState, RobotConfiguration, RobotCallbacks)` -> tạo **RMF Schedule Participant** thật.
   - Cập nhật pose định vị AMCL+EKF (tuyệt đối không dùng ground truth) và battery SOC 4 Hz qua `easy_handle.update(RobotState("L1", [x, y, yaw], soc), current_activity)`.
   - `rmf_task_dispatcher` nhận nhiệm vụ dạng `compose` (4 phase: `go_to_place(pickup)` -> `perform_action(pickup)` -> `go_to_place(dropoff)` -> `perform_action(dropoff)`), tổ chức đấu thầu và trao nhiệm vụ cho robot tối ưu nhất.
   - `rmf_fleet_adapter/mutex_group_supervisor` cấp phát độc quyền các nhóm mutex hành lang hẹp (`narrow_aisle_south`, `narrow_aisle_north`, `large_narrow_*`).
   - `rmf_traffic_schedule_primary` phát hiện xung đột quỹ đạo không-thời gian và chạy giao thức thương lượng `/rmf_traffic/negotiation_notice` -> `negotiation_proposal` -> `negotiation_conclusion`.
2. **Tầng WMS Domain & Safety Supervisor (Mỏng, Không xung đột với Open-RMF):**
   - `TaskEngine` giữ sổ lệnh WMS, kiểm soát toàn vẹn kiện hàng (cấm hủy âm thầm khi đang chở hàng, cấm trùng `parcel_id`), giữ sức chứa `capacity=1` cho trạm pickup & drop-off (kể cả chiếm dụng vật lý) trước khi đẩy lệnh sang `rmf_task_dispatcher`, và theo dõi starvation.
   - `TrafficCoordinator` đóng vai trò **giám sát an toàn độc lập** (không tranh quyền định tuyến hay khóa nút với RMF): kiểm tra khoảng cách va chạm (`<0.50 m`) / near-miss (`<0.65 m`), giám sát `NO_PROGRESS` (tự gọi `easy_handle.more().replan()` khi robot đứng im `>28 s`), giám sát `LIVELOCK`, và gọi `unstable_decommission()` + `unstable_declare_holding()` khi robot bị Stop/Fault.

---

## 4. Truy vết Hoàn chỉnh Một Nhiệm vụ Thực tế (End-to-End Task Trace)

Dưới đây là dấu vết kiểm chứng thực tế của đơn hàng **`TASK-0001` (`parcel_id: UI-AUDIT-01`, `INBOUND_1 -> SORTING_A`)** tạo trực tiếp từ nút **Dispatch Task** trên Web Dashboard khi hệ thống 5 robot Gazebo đang chạy:

| Bước | Thành phần & File nguồn | Hàm / Callback | ROS 2 Topic / Service / Action | Bằng chứng thực tế |
| --- | --- | --- | --- | --- |
| 1. Tạo đơn từ Dashboard | `frontend/src/App.tsx` -> `frontend/src/api.ts` | `handleCreateTask()` -> `api.createTask()` | `POST http://127.0.0.1:15173/api/tasks` | Toast `Created TASK-0001` |
| 2. Backend -> ROS Bridge | `backend/app/main.py` -> `backend/app/ros_bridge.py` | `create_task()` -> `FleetRosBridge.send_control()` | Service `/fleet/control` (`amr_interfaces/srv/FleetControl`, `command="create_task"`) | `success: true`, `task_id: TASK-0001` |
| 3. Ghi sổ WMS & Kiểm tra sức chứa trạm | `ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/fleet_adapter_node.py` | `_on_control()` -> `TaskEngine.create_task()` -> `_dispatch_pending_tasks_to_rmf()` | Topic `/task_api_requests` (`rmf_task_msgs/msg/ApiRequest`, QoS `TRANSIENT_LOCAL + RELIABLE`) | `rmf_request_id: wms-TASK-0001-1798218001574` |
| 4. Open-RMF Bidding & Award | `rmf_task_ros2/rmf_task_dispatcher` <-> `amr_rmf_easy_adapter` | Native RMF Bidder & Dispatcher | `/rmf_task/bid_notice` -> `/rmf_task/bid_response` -> `/rmf_task/dispatch_request` -> `/task_api_responses` | `rmf_task_id: compose.dispatch-0`, awarded to `robot_01` |
| 5. RMF Schedule & Negotiation | `rmf_traffic_ros2/rmf_traffic_schedule`, `rmf_fleet_adapter/mutex_group_supervisor` | `EasyFullControl` planner + `EasyRobotUpdateHandle.update()` | `/rmf_traffic/participants`, `/rmf_traffic/itinerary_set`, `/rmf_traffic/negotiation_notice` -> `negotiation_conclusion` | `participants_count: 5`, `itinerary_updates: 65+`, mutex locked cleanly |
| 6. Chuyển tiếp hop -> Robot Agent | `fleet_adapter_node.py` -> `robot_agent_node.py` | `_make_rmf_callbacks._on_navigate()` -> `_sync_rmf_and_execute()` -> `_on_agent_command()` | Topic `/robot_01/agent_command` (`action: "navigate_to"`) | `robot_01` chuyển sang `NAVIGATING` |
| 7. Điều hướng phân tán Nav2 + Safety Guard | `amr_robot_agent` -> `nav2_bt_navigator` -> `controller_server` -> `velocity_smoother` -> Safety Guard -> Gazebo | `_send_nav2_goal()` -> `_safety_and_control_tick()` | Action `/robot_01/navigate_to_pose`; `/robot_01/cmd_vel_nav` -> `/robot_01/cmd_vel` | Định vị AMCL+EKF (RMSE `0.06–0.10 m`), tới `INBOUND_1` `<0.35 m` |
| 8. Pickup (có xác minh payload) | `fleet_adapter_node.py` -> `robot_agent_node.py` | `_on_action("pickup")` -> dwell `2.0 s` (sim-time) -> `exec_handle.finished()` | `/robot_01/agent_command` (`action: "pickup"`), `/fleet/robot_telemetry` | `payload_picked_up: true`, trạng thái `PICKING_UP -> IN_TRANSIT` |
| 9. Transport & Drop-off | `EasyFullControl` (`go_to_place(SORTING_A)`) -> `_on_action("dropoff")` | Dwell `1.5 s` (sim-time) -> xác minh `has_payload == False` -> `exec_handle.finished()` + auto-vacate về `WAIT_*` | `/robot_01/agent_command` (`action: "dropoff"`), `/fleet/state_json` -> WebSocket `/ws` | `status: COMPLETED`, `payload_dropped_off: true`, `progress: 1.0`, `84.0 s` |

---

## 5. Rủi ro & Lưu ý Vận hành Open-RMF đã Ghi nhận

1. **Persistence của `rmf_traffic_schedule` (`.rmf_schedule_node.yaml`):** Node `rmf_traffic_schedule` tự lưu lịch sử participant vào `.rmf_schedule_node.yaml`; nếu đổi từ `stress_20` sang `dev_1` mà không dọn file này, `/rmf_traffic/participants` vẫn giữ 20 ID cũ. Đã khắc phục bằng tự động xóa trong `scripts/stop_sim.py` (xác nhận `participants_count` trở về chính xác `5` ở regression test).
2. **QoS bắt buộc cho `/task_api_requests` và `/rmf_traffic/participants`:** Bắt buộc dùng `DurabilityPolicy.TRANSIENT_LOCAL` + `ReliabilityPolicy.RELIABLE`; dùng QoS `VOLATILE` mặc định sẽ làm rớt toàn bộ yêu cầu task (đã xác minh và cố định QoS trong `fleet_adapter_node.py`).
3. **Bùng nổ RAM tạm thời khi 4+ robot đàm phán trong kho chật:** Trong soak test 30 phút, khi xảy ra bế tắc 4 robot ở miệng dock `SORTING_B`, trình tìm kiếm A* của `rmf_adapter` tăng RSS tạm thời lên `2036 MiB` trước khi giải phóng về `760 MiB`. Việc khóa trạm vật lý + tự rời dock cụt đã loại bỏ nguyên nhân kích hoạt thương lượng 4 bên (`fleet_adapter` RSS giữ ổn định `133–137 MiB`, tăng chỉ `+2.2 MiB` trong regression 6 phút).
