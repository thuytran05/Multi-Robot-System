# Báo cáo Kiểm toán Hệ thống Độc lập & Gia cố (Phase 7.1) — `warehouse_amr_system`

> **Vai trò:** Senior Robotics System Auditor (độc lập — không mặc định báo cáo Phase 0–7 trước đó là chính xác).  
> **Repository:** `https://github.com/thuytran05/Multi-Robot-System`  
> **Baseline được kiểm toán:** Commit `29b3955` (cuối Phase 7)  
> **Bản đã gia cố & kiểm chứng thực nghiệm:** Commit `ed1b444` + bản vá hậu soak-test (Phase 7.1)  
> **Môi trường kiểm chứng:** ThinkPad P15 Gen 2 (Intel Core i7-11850H 8C/16T, 31 GiB RAM, RTX A3000 6 GiB, Ubuntu 22.04.5 LTS, Docker 29.1.3, Compose 2.40.3). Các container song song (`airport_guide_backend`, `airport_guide_frontend`) không bị tác động trong toàn bộ quá trình kiểm toán.

---

## 1. Tóm tắt Điều hành (Executive Summary)

Cuộc kiểm toán độc lập đối chiếu trực tiếp mã nguồn, đồ thị ROS 2 runtime, log vận hành, ground-truth Gazebo và bài test tải dài 30 phút so với tuyên bố hoàn thành ở commit `29b3955`. Kết quả phát hiện **2 lỗi nghiêm trọng cấp P0**, **6 lỗi mức P1**, **5 lỗi mức P2**, và **2 vấn đề mức P3** — trong đó phát hiện lớn nhất là **Open-RMF ở baseline chỉ được khởi chạy dạng "node chạy nền" (`participants: []`) chứ chưa thực sự tham gia điều phối nhiệm vụ hay thương lượng giao thông**, và **bộ đếm deadlock bị âm tính giả (`deadlock_count = 0` khi 20 robot tắc cứng toàn bộ)**.

Toàn bộ các phát hiện **P0, P1** và phần lớn **P2** trong phạm vi an toàn đã được khắc phục trực tiếp trong Phase 7.1 và xác minh bằng thực nghiệm:
- Hợp nhất kiến trúc về **Open-RMF `EasyFullControl` + `rmf_traffic_schedule` + `rmf_traffic_blockade` + `mutex_group_supervisor` + `rmf_task_dispatcher`** làm nguồn thẩm quyền duy nhất cho định tuyến, lịch trình itinerary, khóa mutex hành lang hẹp, thương lượng giao thông và đấu thầu nhiệm vụ.
- Gia cố an toàn (bật mặc định heartbeat disconnect watchdog, nâng khoảng dừng LiDAR, bảo vệ nguyên vẹn kiện hàng khi cancel/charge, chống race condition khi Resume Fleet, khóa trạm vật lý + tự động rời dock cụt sau drop-off).
- Thiết kế lại phương pháp benchmark công bằng có đối chiếu **ground-truth pose vật lý** và **AMCL RMSE**, xây dựng thêm kho lớn **`warehouse_large` (`36 m × 24 m`)** cho 10–20 robot không sửa mã nguồn lõi, chạy soak test Gazebo 5 robot liên tục **30 phút** (phát hiện & vá triệt để lỗi tắc miệng dock ở phút 23), kiểm chứng đủ **9 trang Dashboard** trực tiếp trên trình duyệt và kiểm chứng cài đặt **clean checkout** cô lập.

---

## 2. Bảng Phân loại Toàn bộ Phát hiện (P0 / P1 / P2 / P3)

### 2.1. P0 — Critical (Nghiêm trọng)

#### `[P0-1]` Open-RMF "Theater Integration": Node lõi được khởi chạy nhưng hoàn toàn không tham gia điều phối
- **Bằng chứng (Baseline `29b3955`):**
  - `ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/fleet_adapter_node.py:174-187`: Hàm `_init_rmf_bridge()` chỉ thực hiện `import rmf_adapter # noqa: F401` và kiểm tra `.exists()` của file YAML rồi đặt `self.rmf_adapter_active = True`.
  - Kiểm chứng live trên `dev_1` baseline: `ros2 topic echo /rmf_traffic/participants --once` trả về **`participants: []`**.
  - `ros2 node info /amr_fleet_adapter`: không có bất kỳ publisher/subscriber/service client nào kết nối `/rmf_traffic/*` hay `/rmf_task/*`; chỉ phát `rmf_fleet_msgs/FleetState` ra `/fleet_states`.
  - Toàn bộ phân bổ nhiệm vụ do `TaskEngine` tự viết và toàn bộ khóa giao thông do `TrafficCoordinator` tự viết thực hiện, bỏ qua `rmf_traffic_schedule_primary`, `rmf_traffic_blockade`, `rmf_task_dispatcher`.
- **Nguyên nhân:** Kiến trúc bị chia đôi — khởi chạy các node Open-RMF trong launch file nhưng chưa tạo đối tượng `rmf_adapter.Adapter` / `EasyFullControl` và chưa khởi chạy `mutex_group_supervisor`.
- **Ảnh hưởng:** Báo cáo Phase 3 tuyên bố tích hợp Open-RMF `PASS` không phản ánh đúng thực tế kỹ thuật; không có đăng ký itinerary, không có traffic negotiation thật và tồn tại kiến trúc trùng lặp.
- **Phương án sửa:** Khởi tạo `rmf_adapter.Adapter.make("amr_rmf_easy_adapter")` + `adapter.node.use_sim_time()`, nạp `easy.FleetConfiguration.from_config_files(...)`, đăng ký toàn bộ N robot qua `easy_fleet.add_robot(...)`, bổ sung node `rmf_fleet_adapter/mutex_group_supervisor`, gửi đơn hàng qua `/task_api_requests` (`TRANSIENT_LOCAL` QoS) tới `rmf_task_dispatcher`, thu hẹp `TrafficCoordinator` thành tầng giám sát an toàn/tiến độ không xung đột. Chi tiết xem [docs/OPEN_RMF_INTEGRATION_AUDIT.md](./OPEN_RMF_INTEGRATION_AUDIT.md).
- **Kết quả kiểm chứng:** **`FIXED & VERIFIED`**. Live `standard_5` Gazebo xác nhận `/rmf_traffic/participants` đủ 5 robot (`id: 0..4`), `65–724` cập nhật `/rmf_traffic/itinerary_set`, `1–485` phiên thương lượng `/rmf_traffic/negotiation_notice` -> `negotiation_conclusion` thành công, và `rmf_task_dispatcher` đấu thầu/giao nhiệm vụ thật (`compose.dispatch-*`).

#### `[P0-2]` Âm tính giả trong Phát hiện Deadlock & Thiếu giám sát Starvation / No-Progress / Livelock
- **Bằng chứng (Baseline `29b3955`):**
  - `benchmarks/bench_stress20_lightweight.json`: `tasks_completed = 0 / 10`, `total_distance_m = 16.92 m`, `total_waiting_time_s = 387.2 s`, nhưng **`deadlock_count = 0`**!
  - `ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/traffic_coordinator.py:255-280`: Hàm `detect_and_resolve_deadlocks()` chỉ tìm chu trình trong đồ thị `wait_for`. Khi robot đang chạy bị chắn bởi robot `IDLE` đỗ cố định trên trục chính (không nằm trong `wait_for`), không có chu trình nào hình thành nên bộ đếm mãi bằng `0`.
- **Nguyên nhân:** Chỉ dùng phát hiện chu trình `wait_for` mà không có progress monitoring độc lập theo quãng đường di chuyển và thời gian chờ đơn hàng.
- **Ảnh hưởng:** Hệ thống có thể tắc nghẽn hoàn toàn (starvation / livelock / blocked-by-idle) nhưng báo cáo vẫn ghi `0 deadlock`.
- **Phương án sửa:** Bổ sung `TrafficCoordinator.monitor_progress()` (phát hiện `NO_PROGRESS` khi dịch chuyển `< 0.20 m` quá `28 s` và tự gọi `robot_handle.more().replan()`, phát hiện `LIVELOCK` khi dao động giữa ≤2 waypoint trong `30 s`) và `TaskEngine.check_starvation()` (cảnh báo & nâng độ ưu tiên đơn chờ > `90 s`). Hiển thị đầy đủ các chỉ số này trên Dashboard và benchmark.
- **Kết quả kiểm chứng:** **`FIXED & VERIFIED`**. Unit test `test_progress_no_progress_livelock_and_collision_thresholds` PASS (`11/11` pytest) và trong soak test 30 phút, bộ giám sát đã thực sự bắt được `NO_PROGRESS` tại `SORTING_B` ở phút 23 thay vì che giấu bằng `deadlock_count = 0`.

---

### 2.2. P1 — High (Cao)

#### `[P1-1]` Watchdog dừng an toàn khi mất kết nối server (`require_fleet_heartbeat`) bị TẮT mặc định
- **Bằng chứng:** `ros2_ws/src/amr_robot_agent/amr_robot_agent/robot_agent_node.py:65` đặt mặc định `require_fleet_heartbeat = False`; `single_robot.launch.py:99-116` không truyền `True`.
- **Nguyên nhân:** Để tiện chạy độc lập khi phát triển Phase 1 nhưng chưa bật lại khi tích hợp hệ thống.
- **Ảnh hưởng:** Vi phạm Rule 11 (chính sách dừng an toàn khi mất kết nối central server).
- **Phương án sửa:** Bật mặc định `require_fleet_heartbeat = True` trong cả `robot_agent_node.py` và `single_robot.launch.py` kèm cửa sổ khởi động `heartbeat_startup_grace_s = 25.0 s` để không báo lỗi giả khi khởi động, và kích hoạt `SAFE_STOP` sau `6.0 s` mất `/fleet/heartbeat`.
- **Kết quả kiểm chứng:** **`FIXED & VERIFIED`** trên toàn bộ các phiên chạy `dev_1`, `standard_5`, `scale_10_large` và soak test 30 phút (`robot_availability_pct = 100.0%`).

#### `[P1-2]` Lỗi vòng đời nhiệm vụ, toàn vẹn kiện hàng (Payload Integrity) và tranh chấp trạm trả hàng
- **Bằng chứng (Baseline `29b3955`):**
  1. `task_engine.py:134` + `fleet_adapter_node.py:399-405`: Hủy task sau khi đã lấy hàng gửi lệnh `idle` làm kẹt hoặc mất dấu `has_payload`.
  2. `task_engine.py:153`: `resume_task()` luôn đổi trạng thái về `ASSIGNED` kể cả khi task đang ở `IN_TRANSIT`.
  3. `fleet_adapter_node.py:728-743`: `send_to_charger` ghi đè `m.active_task_id` mà không giải phóng/tái phân bổ task cũ hoặc kiểm tra robot đang chở hàng.
  4. `fleet_adapter_node.py:753-772`: `send_waypoint` tự bịa một đơn sorting tới `SORTING_A`.
  5. `fleet_adapter_node.py:340-347`: Chỉ khóa `busy_pickups`, bỏ sót `busy_dropoffs` (`SORTING_A..D` có `capacity=1`).
  6. Soak test 30 phút phút 23: Robot vừa trả hàng xong còn đỗ vật lý trong dock cụt `SORTING_B` khiến robot kế tiếp đứng chặn miệng dock.
- **Nguyên nhân:** Thiếu kiểm tra chuyển trạng thái `has_payload`, thiếu lưu `pre_pause_status`, thiếu khóa sức chứa vật lý trên cả trạm pickup và drop-off.
- **Ảnh hưởng:** Nguy cơ mất kiện hàng ảo, kẹt task mồ côi, hoặc đối đầu miệng dock cụt.
- **Phương án sửa:**
  - Chặn hủy task âm thầm khi `payload_picked_up == True` (trừ khi truyền `force=True` xử lý sự cố); cấm trùng `parcel_id` đang hoạt động.
  - Lưu `pre_pause_status` trong `pause_task()` và khôi phục chính xác trong `resume_task()`.
  - Cấm `send_to_charger` khi đang chở hàng; tự động re-queue task chưa lấy hàng trước khi đi sạc.
  - Dùng RMF `go_to_place` trực tiếp cho `send_waypoint`.
  - Xác minh `has_payload: False -> True` tại pickup và `True -> False` tại drop-off trước khi đánh dấu `COMPLETED`.
  - Khóa cả `busy_pickups` lẫn `busy_dropoffs` theo **trạng thái task + chiếm dụng vật lý thực tế**, đồng thời tự động điều robot rời dock cụt `SORTING_*` về ô `WAIT_*` trống sau drop-off.
- **Kết quả kiểm chứng:** **`FIXED & VERIFIED`**. Unit tests (`test_deterministic_seeded_wms_and_battery_guard`) PASS; regression Gazebo 6 phút hậu vá đạt `0` tắc miệng dock, `0` va chạm, `0` near-miss (`min dist = 0.941 m`).

#### `[P1-3]` Phát hiện va chạm dùng pose ước lượng AMCL & ngưỡng `0.42 m` nhỏ hơn đường kính ngoại tiếp robot (`0.553 m`)
- **Bằng chứng:** `traffic_coordinator.py:177` dùng `< 0.42 m` trên pose AMCL; khung robot `0.42 m × 0.36 m` có đường kính ngoại tiếp `0.553 m`. Benchmark cũ không hề đối chiếu `/robot_XX/ground_truth_pose`.
- **Nguyên nhân:** Chọn ngưỡng theo chiều dài thay vì đường kính xoay và bỏ qua kênh ground-truth chỉ dành cho đánh giá (Rule 9).
- **Ảnh hưởng:** Có thể bỏ sót va chạm góc (`0.42–0.55 m`) và không đo được sai số định vị AMCL.
- **Phương án sửa:** Nâng ngưỡng trong `TrafficCoordinator` lên `0.50 m` (va chạm cứng) và `0.65 m` (near-miss), đồng thời bổ sung bộ kiểm toán ground-truth độc lập trong `scripts/run_benchmark.py` và `scripts/run_soak_test.py` đo trực tiếp `gt_physical_collisions`, `gt_near_misses`, `gt_min_inter_robot_dist_m`, và `amcl_localization_rmse_m` / `max_err_m`.
- **Kết quả kiểm chứng:** **`FIXED & VERIFIED`**. Đo thực tế trên Gazebo 5–10 robot cho thấy AMCL RMSE `0.060–0.105 m`, đồng thời phơi bày trung thực các trường hợp va chạm trong cấu hình `20 m × 15 m` quá tải (`stress_20` compact).

#### `[P1-4]` Trộn lẫn đồng hồ tường (`time.monotonic()` / `time.time()`) với ROS Simulation Clock (`/clock`)
- **Bằng chứng:** `robot_agent_node.py:408-453` tính tiêu hao pin, thời gian chờ và timeout vận tốc bằng `time.monotonic()` trong khi timer chạy theo `/clock`. `fleet_adapter_node.py:370,411,502` trộn lẫn `time.monotonic()` và `time.time()`.
- **Nguyên nhân:** Dùng trực tiếp đồng hồ hệ điều hành thay vì `self.get_clock().now()`.
- **Ảnh hưởng:** Khi `RTF < 1.0` (ví dụ `scale_10` ở `0.85`), watchdog vận tốc dễ ngắt sớm và mô hình pin/waiting time bị lệch theo tỷ lệ `1/RTF`.
- **Phương án sửa:** Thống nhất dùng `self.get_clock().now().nanoseconds * 1e-9` (có fallback an toàn trước khi `/clock` chạy) cho toàn bộ tích phân pin, waiting time, watchdog lệnh, dwell pickup/dropoff, retry Nav2 và thời lượng task.
- **Kết quả kiểm chứng:** **`FIXED & VERIFIED`** trên mọi bài chạy Gazebo (`dev_1`, `standard_5`, `scale_10_large`, soak test 30 phút).

#### `[P1-5]` Phương pháp Benchmark cũ không công bằng & thiếu `commit_sha`
- **Bằng chứng:** 5 file `benchmarks/bench_*.json` cũ đều ghi `"commit_sha": "unknown"`, dùng số lượng task khác nhau (`2, 5, 6, 8, 10`) và thời gian chạy khác nhau (`150 s, 180 s, 110 s`), không có warm-up, không tính delta trong cửa sổ đo, và gộp chung task chưa kịp xong khi hết giờ với task thất bại (`dev_1` bị báo `50%` success rate dù không có task nào fail).
- **Nguyên nhân:** Thiếu chuẩn hóa harness và chưa mount `.git:ro` vào container `amr_ros`.
- **Ảnh hưởng:** Không thể so sánh công bằng giữa các profile 1 / 5 / 10 / 20 robot.
- **Phương án sửa:** Viết lại `scripts/run_benchmark.py` theo chuẩn Phase 7.1 (cùng `seed=42`, `warmup=12s`, `10` task, `arrival_interval=6s`, `duration=180s`, tính delta, tách bạch `completed / in_progress_at_cutoff / pending_at_cutoff / failed`, đo ground-truth & lặp 2 trial cho `standard_5`), mount `../.git:/workspace/.git:ro`. Xem [docs/BENCHMARK_METHODOLOGY.md](./BENCHMARK_METHODOLOGY.md).
- **Kết quả kiểm chứng:** **`FIXED & VERIFIED`** với 8 file JSON `benchmarks/fair_*.json` mang đúng `commit_sha: "ed1b444"`.

#### `[P1-6]` Tên container/network/volume bị hard-code trong `docker/compose.yaml`, `validate_tf.py` bỏ sót duplicate publisher, và `make stop-sim` tự giết shell
- **Bằng chứng:**
  1. `docker/compose.yaml:17,60,101,112,117-121` cố định `warehouse_amr_ros`, `warehouse_amr_net` -> clean checkout song song bị đụng tên.
  2. `scripts/validate_tf.py` đã trả về `PASS` ngay cả khi có tới 2 `/robot_01/ekf_filter_node` và 2 `/robot_01/robot_state_publisher` chạy chồng nhau.
  3. `Makefile:70` (`pkill -f 'ros2 launch ...'`) tự khớp và giết chính subshell `bash -c` trước khi dọn các tiến trình con, để lại process mồ côi.
  4. `fleet_adapter_node.py` khi `resume_fleet` gặp race condition `0.15 s` khiến các robot vừa resume bị hiểu nhầm là `faulted` và hủy task.
- **Phương án sửa:** Tham số hóa `docker/compose.yaml` qua `${AMR_RESOURCE_PREFIX:-warehouse_amr}`; siết chặt `validate_tf.py` bắt buộc `len(pub_nodes) == len(set(pub_nodes))` và tối đa 1 publisher mỗi loại/robot; thay `pkill` bằng `scripts/stop_sim.py` dùng `psutil` + xóa `.rmf_schedule_node.yaml`; thêm `resume_grace_until_sim_s` và gửi song song lệnh resume trực tiếp tới từng agent.
- **Kết quả kiểm chứng:** **`FIXED & VERIFIED`**. Kiểm chứng clean checkout song song (`warehouse_amr_clean_audit`, `ROS_DOMAIN_ID=88`, ports `18180/15273`) PASS 100%, `scenario_12_stop_fleet` trên 5 robot PASS (`all_stopped=True, all_resumed=True`).

---

### 2.3. P2 — Medium (Trung bình)

| ID | Thành phần | Mô tả & Bằng chứng | Khắc phục & Trạng thái |
| --- | --- | --- | --- |
| `P2-1` | `robot_agent_node.py` | Khoảng dừng LiDAR `0.28 m` từ `laser_link` (`x=+0.10m`) chỉ chừa `0.17 m` trước cản trước (`x=+0.21m`), nhỏ hơn quãng đường phanh `~0.28 m`; góc quét `±30°` hẹp; thiếu kiểm tra scan stale. | Mở rộng nón `±40°`, giảm tốc tỷ lệ `<0.55 m`, dừng cứng `<0.36 m` (`0.25 m` trước cản), chặn tiến khi scan stale `>2.0 s` và ép vận tốc `0` khi `PICKING_UP`/`DROPPING_OFF`. **`FIXED & VERIFIED`** |
| `P2-2` | `warehouse_system.launch.py`, `App.tsx`, `ros_bridge.py` | Hard-code đường dẫn kho `warehouse_sorting` (`20m × 15m`) và `SIM_ENGINE` tĩnh từ env container. | Tham số hóa `warehouse_layout` (`auto` / `warehouse_sorting` / `warehouse_large`), tự đồng bộ `sim_engine` và kích thước bản đồ thật từ `/fleet/state_json`. **`FIXED & VERIFIED`** |
| `P2-3` | `backend/app/storage.py`, `frontend/src/App.tsx` | `_seen_keys` trong `FileBackedMemoryStorage` tăng vô hạn (nguy cơ leak RAM khi chạy dài); WebSocket reconnect không tự nạp lại `/api/layout`; `LiveMapCanvas` chưa vẽ tuyến vật cản động. | Giới hạn `_seen_keys` dạng ring buffer (`4 × max_memory_events`), tự nạp lại `/api/layout` + `/api/fleet` khi `ws.onopen`, vẽ đường tuần tra `dynamic_obstacles`. **`FIXED & VERIFIED`** |
| `P2-4` | `config/fleet/stress_20.yaml` | 11/20 robot spawn trực tiếp trên nút trục chính trong kho nhỏ `20m × 15m`, gây tắc cứng và va chạm vật lý (`6` GT collisions). | Giữ nguyên `20m × 15m` làm kịch bản mặc định 5 robot; xây dựng `warehouse_large` (`36m × 24m`) với 20 ô đỗ/sạc ngoài trục chính (`scale_10_large`, `stress_20_large`) -> `0` va chạm GT. **`FIXED & VERIFIED`** |
| `P2-5` | `amr_diff_drive.urdf.xacro` | Bánh xe (`y=±0.16 ± 0.016m, z=0..0.087m`) giao hình học với hộp khung (`y=±0.18m, z=0.035..0.175m`); Gazebo bỏ qua va chạm parent-child nên vẫn mô phỏng ổn nhưng chưa chuẩn CAD. | Giữ tương thích động học hiện tại (`wheel_diameter=0.087m` CONFIRMED_SPEC), ghi nhận minh bạch trong [docs/KNOWN_LIMITATIONS.md](./KNOWN_LIMITATIONS.md) để cập nhật khi có CAD thật ở Phase 8. **`DOCUMENTED`** |

---

### 2.4. P3 — Low (Thấp)

| ID | Thành phần | Mô tả & Bằng chứng | Khắc phục & Trạng thái |
| --- | --- | --- | --- |
| `P3-1` | `nav2_params_template.yaml`, Python nodes | Cảnh báo `current_goal_checker`/`current_progress_checker` ở Nav2 và traceback `rcl_shutdown already called` khi nhấn SIGINT. | Khai báo rõ `current_goal_checker`/`current_progress_checker` và bọc `if rclpy.ok(): rclpy.shutdown()` tại 3 node Python. **`FIXED & VERIFIED`** |
| `P3-2` | `amr_diff_drive.urdf.xacro` | Gazebo Harmonic in cảnh báo `XML Element[gz_frame_id] not defined in SDF` (vẫn gắn đúng frame `robot_XX/laser_link` và `robot_XX/imu_link`). | Vô hại ở Gazebo Harmonic `8.16.0` (đã xác nhận frame chính xác qua `validate_tf.py`), ghi nhận trong [docs/KNOWN_LIMITATIONS.md](./KNOWN_LIMITATIONS.md). **`DOCUMENTED`** |

---

## 3. Kiểm toán Robot, Kinematics, Localization, Nav2 & An toàn (Mục 3)

| Hạng mục kiểm tra | Trạng thái | Bằng chứng mã nguồn & thực nghiệm |
| --- | --- | --- |
| Differential Drive Kinematics | **`PASS`** | `diff_drive_profile.yaml`: `wheel_diameter=0.087 m`, `wheel_radius=0.0435 m` (`CONFIRMED_SPEC`), `wheel_separation=0.32 m` (`SIMULATION_ASSUMPTION`). `gz-sim-diff-drive-system` khớp 100% với `lightweight_fleet_sim.py` (`vl = vx - wz*sep/2`, `vr = vx + wz*sep/2`). |
| URDF / Xacro & Collision Geometry | **`PASS (with P2-5 note)`** | Khung `0.42×0.36×0.14 m`, 2 bánh chủ động (`mu=1.2`), 2 caster thấp ma sát (`mu=0.01`), LiDAR tại `x=0.10, z=0.19 m`. Đã đo `/robot_01/scan` thực tế trong Gazebo (`min=0.884 m`, `close(<0.5m)=[]`): **không tự chắn tia LiDAR**. |
| TF Ownership & Namespace Isolation | **`PASS`** | `gz-sim-diff-drive-system` chuyển hướng `<tf_topic>/${ns}/gz_tf_disabled</tf_topic>`; `gz_robot_bridge` không bridge `/tf`. `validate_tf.py` (đã siết chặt cấm trùng publisher) PASS `dev_1` (3), `standard_5` (15), `scale_10_large` Gazebo (30), `stress_20_large` (21). |
| Ground-Truth Isolation | **`PASS`** | `ekf_template.yaml` chỉ hợp nhất `odom/unfiltered` (`vx, vyaw`) + `imu/data` (`vyaw`). `amcl_template.yaml` chỉ dùng `/<ns>/scan` + `/map`. `robot_agent_node.py` chỉ đọc TF `map -> <ns>/base_footprint`. Không có node định vị nào subscribe `/<ns>/ground_truth_pose` (chỉ dùng trong benchmark/soak để đánh giá). |
| AMCL + EKF Accuracy (Đo so với GT) | **`PASS`** | Đo trực tiếp trên Gazebo: `dev_1` RMSE `0.132 m`; `standard_5` RMSE `0.101–0.105 m` (và `0.0604 m` trong soak test 30 phút); `scale_10_large` RMSE `0.104 m`. |
| Nav2 & Local Costmap | **`PASS`** | Regulated Pure Pursuit (`desired_linear_vel=0.55 m/s`), `velocity_smoother` -> `cmd_vel_nav` -> Safety Guard -> `cmd_vel`. Tránh vật cản tĩnh chưa map (`pallet_south_01`) và vật cản động (`pedestrian_01`) thành công. |
| Safety Velocity Guard & Watchdog | **`PASS`** | 20 Hz, `cmd_timeout_s=0.5 s` (theo `/clock`), `require_fleet_heartbeat=True` mặc định (`6.0 s` timeout), LiDAR `±40°` slowdown `<0.55 m` / stop `<0.36 m` + stale scan guard `2.0 s`, Stop Fleet & Resume Fleet PASS cho 1 và 5 robot. |
| Simulation Clock Consistency | **`PASS`** | Toàn bộ node Gazebo đặt `use_sim_time=True`, `adapter.node.use_sim_time()` bật cho Open-RMF C++ node, và các phép đo thời gian/pin/watchdog dùng ROS clock. |

---

## 4. Kiểm toán Dashboard End-to-End 9 Trang (Mục 8)

Kiểm chứng trực tiếp bằng trình duyệt thật tại `http://127.0.0.1:15173` khi hệ thống `standard_5` Gazebo + Open-RMF đang chạy thực tế (`5` robot, `ROS_DOMAIN_ID=77`), kết hợp xác minh độc lập qua API backend và test reconnect WebSocket:
- **Trạng thái kết nối:** Sidebar hiển thị `WebSocket: CONNECTED`, `ROS 2 Fleet: LIVE`, `Profile: standard_5`, `Domain ID: 77`. **0 lỗi console JavaScript**.
- **Không dùng mock data:** Toàn bộ 9 trang (`Overview`, `Live Map`, `Robot Management`, `Task Management`, `Traffic Management`, `Charging Management`, `Analytics`, `Event Logs`, `Settings`) hiển thị dữ liệu trực tiếp từ `/ws` và `/api/*`.
- **Tạo task thật từ UI -> robot thực hiện hoàn tất:** Nhập `UI-AUDIT-01` (`INBOUND_1 -> SORTING_A`) trên trang **Task Management** -> nhấn **Dispatch Task** -> backend tạo `TASK-0001`, gửi `rmf_task_dispatcher` (`compose.dispatch-0`), giao cho `robot_01` trong Gazebo, xác nhận `payload_picked_up: true`, `payload_dropped_off: true`, và kết thúc **`COMPLETED`** sau `84.0 s`.
- **Kiểm tra nút điều khiển:** `Stop Fleet (SW)` hiển thị huy hiệu đỏ `SOFTWARE STOP ACTIVE`, dừng toàn đội; `Resume Fleet` gỡ khóa an toàn sạch. Các nút tính năng Phase 8/chưa hỗ trợ (Hot-Swap Fleet Size, Real Hardware ESP32-S3) bị vô hiệu hóa trung thực.
- **Kiểm tra WebSocket Reconnect:** Đã xác minh đóng/mở lại kết nối `ws://127.0.0.1:15173/ws` (`WS_RECONNECT_TEST_1` & `WS_RECONNECT_TEST_2`) tự động nối lại và nạp đồng bộ cả `/api/layout` lẫn `/api/fleet`.

---

## 5. Kiểm toán Cài đặt Clean Checkout (Mục 9)

- **Thủ tục thực nghiệm:** Thực hiện `git clone` sạch vào `/tmp/warehouse_amr_clean_audit`, cấu hình cô lập hoàn toàn (`COMPOSE_PROJECT_NAME=warehouse_amr_clean_audit`, `AMR_RESOURCE_PREFIX=warehouse_amr_clean_audit`, `AMR_ROS_DOMAIN_ID=88`, `BACKEND_PORT=18180`, `FRONTEND_PORT=15273`).
- **Kết quả:** Toàn bộ chuỗi lệnh theo `docs/INSTALLATION.md` — `make check-env`, `make up`, `make build-ros`, `docker compose restart amr_backend`, `make test` (`11 passed in 0.69s`), `make start-sim FLEET_PROFILE=dev_1 SIM_ENGINE=lightweight`, `make validate-tf` (`PASS`), `curl /api/health` (`ros_domain_id: 88, rmf_adapter_active: true, participants_count: 1`), `make stop-sim`, `make clean-project` — đều **`PASS`** không phụ thuộc file cục bộ của máy phát triển.
- **Cô lập host:** Trong suốt kiểm thử clean checkout, cả `warehouse_amr_*` (`Up 2 hours`) lẫn `airport_guide_backend` / `airport_guide_frontend` (`Up 4 hours`) giữ nguyên uptime.
- **Phạm vi trung thực:** Kiểm thử clean checkout thực hiện trong thư mục tạm tách biệt trên cùng máy phát triển ThinkPad P15 Gen 2; **chưa** kiểm thử trên một máy vật lý thứ hai độc lập.
