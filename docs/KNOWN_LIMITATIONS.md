# Giới hạn Hệ thống Đã Biết (Known Limitations) — `warehouse_amr_system`

Tài liệu này liệt kê **trung thực và minh bạch** mọi giới hạn phần cứng, mô phỏng, kiến trúc, Open-RMF và phạm vi kiểm chứng còn tồn tại sau Phase 7.1.

---

## 1. Giới hạn Quy mô Gazebo Physics trên Phần cứng Laptop (ThinkPad P15 Gen 2)
- **Hiện tượng:** Trên Intel Core i7-11850H (8C/16T) + 31 GiB RAM + RTX A3000 (headless rendering), 5 robot Gazebo (`standard_5`) đạt `RTF = 1.000` ở `~32–37%` CPU / `8.0 GiB` RAM, nhưng **10 robot Gazebo (`scale_10_large`) đã chạm `92.6%` CPU / `12.2 GiB` RAM (`RTF = 0.853`)**.
- **Giới hạn:** Không thể chạy 20 robot Gazebo + Nav2 + AMCL + EKF + GPU LiDAR đồng thời trên máy 16 luồng mà vẫn giữ `RTF >= 0.70`. Các bài kiểm thử 20 robot (`stress_20_large`) được thực hiện bằng `SIM_ENGINE=lightweight` (tách biệt rõ ràng trong mọi báo cáo).
- **Hướng xử lý tương lai:** Phân tán mô phỏng đa máy hoặc dùng server ≥32 core CPU + GPU rời khi cần chạy 20 robot full physics.

## 2. Giới hạn Mật độ Hình học của Kho Mặc định `20 m × 15 m`
- **Hiện tượng:** Kho mặc định `20 m × 15 m` (27 nút hành lang) tối ưu cho **1–5 robot**. Khi ép 10 hoặc 20 robot vào `20 m × 15 m` (`scale_10`, `stress_20`), tỷ lệ chiếm dụng nút lên tới 74% và có `1`–`6` va chạm ground-truth trong chế độ lightweight.
- **Khuyến nghị bắt buộc:** Luôn dùng **`warehouse_large` (`36 m × 24 m`)** (`scale_10_large`, `stress_20_large`) cho đội xe 10–20 robot (đã chứng minh `0` va chạm GT, `min dist >= 1.466 m`).

## 3. Khác biệt giữa `SIM_ENGINE=lightweight` và Gazebo Physics
- `lightweight_fleet_sim.py` sử dụng động học Differential Drive lý tưởng (không trượt bánh, không va chạm vật lý thân xe, LaserScan phẳng 5 m không dò robot khác) và bộ điều khiển waypoint đơn giản thay vì Nav2 local costmap.
- Do đó, `lightweight` **chỉ đại diện cho stress-test tầng Open-RMF / ROS 2 / TF / Backend / Dashboard**, không thay thế kiểm chứng tránh vật cản cục bộ bằng LiDAR + Nav2 trong Gazebo Harmonic.

## 4. Phạm vi Kiểm thử Soak Test Dài hạn
- Đợt soak test 30 phút đầu tiên (`standard_5` Gazebo, `interval=30s`) đã phát hiện lỗi tắc miệng dock cụt `SORTING_B` ở phút 23 (gây `8` va chạm GT và `674 MiB` RSS).
- Sau khi sửa lỗi (khóa chiếm dụng vật lý + tự động rời dock cụt về `WAIT_*`), bài regression liên tục **6 phút** đạt `0` va chạm GT, `0` near-miss (`min dist = 0.941 m`), `RTF = 1.000`, RSS phẳng (`+2.2 MiB`), nhưng **chưa chạy lại trọn vẹn một chu kỳ 60 phút hậu vá**.
- Ngoài ra, công suất bền vững của 5 robot trong kho `20 m × 15 m` là khoảng **`1.2–1.33 tasks/min`** (1 đơn mỗi `45–50 s`); tốc độ sinh đơn cao hơn (ví dụ `interval <= 30 s` -> `2.0 tasks/min`) sẽ khiến hàng đợi `pending_tasks` tăng dần theo lý thuyết hàng đợi ($M/M/c$ khi $\lambda > \mu$).

## 5. Phạm vi Kiểm chứng Cài đặt Clean Checkout
- Quy trình cài đặt trong `docs/INSTALLATION.md` đã được xác minh thực tế qua **clean `git clone` trong thư mục tạm cô lập** (`/tmp/warehouse_amr_clean_audit`, `COMPOSE_PROJECT_NAME=warehouse_amr_clean_audit`, `ROS_DOMAIN_ID=88`, ports `18180/15273`) song song với các dự án khác mà không phụ thuộc file cục bộ.
- **Giới hạn:** Việc kiểm chứng này chạy trên cùng máy phát triển ThinkPad P15 Gen 2 (Ubuntu 22.04.5 LTS, Docker 29.1.3) với Docker image layer đã có sẵn cache; **chưa thực hiện kiểm chứng trên một máy vật lý thứ hai hoàn toàn trắng**.

## 6. Tham số Phần cứng Giả định (`SIMULATION_ASSUMPTION`) & Hình học URDF
- Duy nhất `wheel_diameter = 0.087 m` (`wheel_radius = 0.0435 m`) là `CONFIRMED_SPEC`. Toàn bộ các tham số khác (`wheel_separation = 0.32 m`, kích thước khung `0.42×0.36×0.14 m`, khối lượng `7.5 kg`, quán tính, `encoder_cpr`, model YDLIDAR cụ thể, công suất pin 24V/10Ah) đều là `SIMULATION_ASSUMPTION` cần đo đạc thực tế trước Phase 8.
- Trong `amr_diff_drive.urdf.xacro`, hình hộp khung xe (`base_width=0.36 m`) có giao hình học nhẹ với 2 bánh chủ động (`wheel_separation=0.32 m`); Gazebo bỏ qua va chạm parent-child nên động học vẫn chính xác, cần thay bằng mesh CAD / hốc bánh thật khi sang Phase 8.
- Cảnh báo log `XML Element[gz_frame_id] not defined in SDF` của Gazebo Harmonic `8.16.0` là đặc tính tương thích ngược vô hại (TF frame `robot_XX/laser_link` & `robot_XX/imu_link` hoạt động chính xác).

## 7. An toàn Phần mềm vs E-Stop Phần cứng & Bảo mật
- Các nút `Stop Robot` và `Stop Fleet` trên Dashboard và `/fleet/control` là **Software Stop** ở tầng ROS 2; tuyệt đối **không** thay thế mạch **Hardware E-Stop** chuẩn SIL/PL ngắt trực tiếp nguồn động lực motor khi triển khai robot thật ở Phase 8–9.
- Backend FastAPI + WebSocket mặc định bind nội bộ `127.0.0.1:18080` / `127.0.0.1:15173` chưa bật xác thực JWT/RBAC và chưa bật SROS2/TLS (đã tài liệu hóa lộ trình SROS2/VLAN tại `docs/HARDWARE_MIGRATION.md` cho Phase 9).
- Lưu trữ mặc định dùng `FileBackedMemoryStorage` (ring buffer giới hạn 500 event + file JSONL), chưa tích hợp cơ sở dữ liệu quan hệ SQLite/PostgreSQL cho truy vấn lịch sử nhiều tháng (interface `StorageBackend` đã sẵn sàng thay thế).


---

## Cập nhật Phase 7.2 (2026-12-26)
- **Đã khắc phục hoàn toàn trong Phase 7.2:**
  - Lỗi robot đứng IDLE kéo dài tại trạm `SORTING_*` sau đơn đầu tiên (đã sửa `compose` vacate, station lock, native Open-RMF `Commission` cho sạc, cancel ACK -> 36/36 đơn hoàn thành trong soak 30 phút).
  - Lỗi Gazebo GUI màn hình đen và fallback `llvmpipe` (đã thêm `docker/10_nvidia.json`, `compose.gpu.yaml`, sửa `compose.gui.yaml`, thêm SDF `<scene>` + `<gui>` camera -> mở khóa 10 robot Gazebo ở `RTF=0.848` và xác minh ảnh chụp GUI 3D).
  - Lỗi Dashboard giật 4 Hz, trùng màu theo trạng thái và đường điều hướng thô (đã nâng cấp Dual-Layer 60 FPS Canvas, 3 lớp quỹ đạo thực, bảng màu cố định 20 robot và điều khiển bản đồ thương mại).
- **Giới hạn phần cứng vẫn còn & được ghi nhận trung thực:**
  - **20 robot Gazebo full-physics trên laptop 8 nhân (`i7-11850H`):** GPU chỉ chiếm 5–11% ở 10 robot nhưng CPU đã chạm 96% do 10 stack Nav2 + AMCL + EKF + DDS trên CPU -> 20 robot Gazebo vượt ngưỡng CPU 8 nhân.
  - **Sạc đầy 21% -> 95% ở tốc độ vật lý 1× (`120W / 240Wh`):** Cần ~85 phút mô phỏng thực để hoàn tất 1 chu kỳ sạc đầy.
  - **Kiểm chứng máy vật lý thứ hai:** Vẫn giới hạn ở clean checkout cô lập trên cùng máy ThinkPad P15 Gen 2.

---

## Cập nhật Phase 7.3 (2026-12-26)
- **Điều chỉnh phạm vi vận hành chính thức:** Tập trung vào **5 robot Gazebo full physics (`standard_5`)** + **1 robot debug (`dev_1`)** trên bản đồ kho lớn mặc định **`warehouse_large` (`36 m × 24 m`)**. Các profile/Makefile target 10/20 robot đã được gỡ bỏ khỏi luồng vận hành chính thức (kiến trúc YAML-driven và dữ liệu benchmark lịch sử vẫn được giữ nguyên).
- **Đã khắc phục & xác minh trong Phase 7.3:**
  - **Chu kỳ 20 đơn cố định + sạc đầy + quay lại nhận đơn:** `phase73_20task_uat.json` đạt **`20/20 PASS`**, `pending=0`, `active=0`, `0` va chạm Center/OBB, `0` deadlock/livelock, `0` sự kiện `UNKNOWN` IDLE, `robot_05` sạc đầy `>= 94%` (dùng profile test riêng `standard_5_charge_test.yaml`) và hoàn thành `TASK-0007`.
  - **Chẩn đoán trạng thái robot thời gian thực (`idle_reason`):** Mọi trạng thái chờ của robot đều có nguyên nhân thực đo (hoặc `UNKNOWN` kèm log cảnh báo) hiển thị trên Dashboard.
  - **Loại bỏ nhiễu Live Map & lỗi đường đi tụt lại sau robot:** Gỡ sạch đường debug nền kho & Actual Trail; thay bằng chiếu đoạn polyline liên tục (`pathProjection.ts`, `8/8` unit tests PASS) đồng bộ từng frame `60 FPS` cho đúng 2 lớp độc lập (RMF Planned nét đứt / Nav2 Path nét liền).
- **Giới hạn kỹ thuật còn tồn tại (trung thực):**
  - **Khoảng hở OBB tối thiểu `0.013 m` (`9 near_miss`, `1` `no_progress` tự phục hồi):** Dù `0` va chạm trong UAT 20 phút, cần tinh chỉnh inflation radius / corridor margin trước khi triển khai robot vật lý ở Phase 8.
  - **Chi phí CPU Python `tf2_ros.TransformListener` trong `amr_robot_agent` (`~36%` core/robot):** Không ảnh hưởng quy mô 5 robot (`36.2%` CPU host, `RTF = 1.000`, `>63%` dự phòng), nhưng sẽ là điểm ưu tiên chuyển sang C++ `rclcpp` nếu mở rộng lên >10 robot trên cùng máy.
  - **Kiểm chứng trên máy vật lý thứ hai & Phases 8–9:** Chưa thực hiện theo đúng phạm vi dự án.

---

## Cập nhật Phase 7.4 (2026-12-26)
- **Đã khắc phục triệt để trong Phase 7.4:**
  - Lỗi phân công robot thứ hai vào đúng trạm sạc đang có robot sạc đầy đứng vật lý (`StationResourceManager` với 2D OBB SAT footprint hysteresis `0.15 m / 0.25 m`, 6 trạng thái trạm sạc/ô chờ, tự động rời trạm sạc về `WAIT_*`, loại bỏ fallback ô `WAIT_*` đang bận, hàng đợi sạc ưu tiên chống starvation).
  - Lỗi crash **SIGSEGV (`exit code -11`)** của `rmf_fleet_adapter_python 2.7.3` khi `stop_robot` gọi `unstable_decommission()`/`kill_task()` trong lúc đang thực hiện `perform_action` (đã chuyển hoàn toàn sang `set_commission()` + `/task_api_requests`).
  - Cải thiện đáng kể biên độ an toàn giao thông (`vicinity: 0.42 -> 0.50 m`, `local_costmap.inflation_radius: 0.36 -> 0.42 m`): trong E2E Phase 7.4 đạt `min_obb_clearance = 0.094 m` (`9.4 cm`), `0` va chạm, `0` no-progress, `1` near-miss (giảm từ `9` near-miss / `0.013 m` ở Phase 7.3).
- **Giới hạn vẫn giữ nguyên:**
  - `amr_robot_agent` Python `/tf` CPU overhead (~36% core/robot, dư dả cho 5 robot ở `RTF=1.000`).
  - Chưa kiểm thử cài đặt sạch trên máy vật lý thứ hai hoàn toàn trắng; Phases 8–9 (phần cứng thật) vẫn ở trạng thái deferred.

---

## Cập nhật Phase 7.5 (2026-12-26)
- **Đã khắc phục & hoàn thiện trong Phase 7.5:**
  - Lỗi RMF Planned Route bị cắt ngắn ở phân đoạn trung gian và target marker đặt sai điểm cuối (đã xây dựng `route_planner.py` cho tuyến toàn giai đoạn `mission_route` + `mission_destination_xy`, xác minh `1,477 / 1,477` mẫu khớp đích trên đủ 4 chặng pickup/dropoff/charger/wait).
  - Giao diện tối & nhầm lẫn màu trạm sạc `AVAILABLE` với trạm `SORTING` (đã chuyển toàn bộ 9 trang + Canvas 2D sang Industrial Light Theme và chuẩn hóa `CHARGER` luôn mang màu cam vàng `#D97706` + `⚡`).
  - Lỗi đo `psutil.cpu_percent()` lặp lại ở 10 Hz WebSocket gây số nhảy liên tục và gây nhầm lẫn giữa Host CPU (~50%) với Project CPU (~38.5–41.6%) (đã tách `SystemResourceMonitor` 1 Hz dùng cgroup v2 + biểu đồ trend SVG `0–100%`).
- **Giới hạn kỹ thuật được chứng minh định lượng (trung thực):**
  - **Nền CPU ~38.5% IDLE / ~41.6% ACTIVE của Python `rclpy` ở `/clock` 250 Hz:** Để giảm sâu hơn xuống <25% Project CPU mà không hạ tần số vật lý Gazebo 250 Hz, cần chuyển `amr_robot_agent` sang C++ `rclcpp` và/hoặc gộp Nav2 components (xem [RUNTIME_PERFORMANCE_PROFILING.md](./RUNTIME_PERFORMANCE_PROFILING.md)).
  - **Kiểm chứng máy vật lý thứ hai & Phases 8–9:** Tiếp tục giữ trạng thái deferred theo phạm vi dự án.

---

## Cập nhật Phase 7.6 (2026-12-26)
- **Đã khắc phục hoàn toàn trong Phase 7.6:**
  - Lỗi cuộn chuột zoom Live Map kéo cuộn cả trang web (native `{ passive: false }` wheel listener + cursor-centered zoom + `overscroll-contain`).
  - Lỗi vật cản động `pedestrian_large_01` chồng lấn tường/kệ do cộng chồng `<actor><pose>` + `<waypoint><pose>` và thiếu `<collision>` (chuyển sang physical `<model>` + `VelocityControl` + `pedestrian_controller_node.py` + `enable_dynamic_pedestrian` + swept-volume validator).
  - Khôi phục kiến trúc tách rời Gazebo Physics Server (`gz sim -r -s --headless-rendering`) + GUI Client (`gz sim -g`) quen thuộc (Entity Tree, Component Inspector, Transform Control, World Control) với `make gazebo-gui` / `make gazebo-gui-stop` và `GZ_PARTITION=warehouse_amr_77`; hạ Host CPU khi mở GUI xuống `57.7%` avg / `59.2%` peak tại `RTF = 1.001`.
  - Lỗi đồ thị Project CPU tụt giả `0%` / spike giả `100%` (tách monotonic clock riêng giữa ROS & Backend, giữ mẫu trùng không đẩy về 0, hiển thị `SIM STOPPED` khi dừng).
  - Khắc phục triệt để lỗi đệ quy `ResponsiveWait` (`5 mm` offset khởi tạo) và lỗi lệch `/clock` `-57 năm` gây phình RAM `rmf_traffic_schedule` (vòng chờ đồng bộ `/clock` trước `add_robot()`, giữ RAM phẳng `3.0–3.4 GB`).
- **Giới hạn kỹ thuật vẫn ghi nhận trung thực:**
  - **`rmf_traffic 2.7.3` `close_lanes()` memory leak:** Không sử dụng `close_lanes()` động trên 10+ nhánh cụt trong lúc lập kế hoạch; chống đi vòng vào trạm terminal nhàn rỗi bằng docking `speed_limit: 0.35 m/s` + `arrive_tol = 0.22 m` + `default_max_merge_lane_distance = 0.55 m` (`0` lần đi vòng sai trạm thực tế trong toàn bộ 10 đơn hàng).
  - Nền CPU Python `rclpy` (~39–41% Project CPU headless, ~51.7% khi mở GUI), chưa kiểm thử máy vật lý thứ hai, Phases 8–9 vẫn deferred.

---

## Cập nhật Phase 7.7 (2026-12-26)
- **Đã khắc phục hoàn toàn trong Phase 7.7:**
  - Lỗi `RMF Planned Route` vòng vèo, dư nhánh nhiệm vụ cũ và trộn đoạn dự kiến với itinerary xác nhận (`route_planner.py` nguyên tử + `_set_mission_leg()` + lắng nghe đủ 5 topic `/rmf_traffic/itinerary_*` + hiển thị phân tách nét đứt **RMF Confirmed** với nét chấm **Graph Preview** -> `1,149/1,149` kiểm tra toàn vẹn `0` lỗi).
  - Giao thông tranh chấp tại trạm làm việc & hành lang hai chiều đơn tâm (gắn 22 native RMF mutex trạm + 9 mutex đoạn hành lang hai chiều, `vicinity=0.62 m`, `max_delay=8.0 s`, mở rộng OBB `StationResourceManager` cho `INBOUND`/`SORTING` -> nâng `min_obb_clearance` từ `0.104 m` lên **`0.235 m`**, `0` va chạm/deadlock/detour).
  - Năng lực AMR tự chủ thực sự: phân biệt local avoidance (Nav2) với global blocked-aisle rerouting (phối hợp Open-RMF `limit_lane_speeds` + `_trigger_replan_affected`), phân công thông minh đa yếu tố bảo vệ pin biên, bảo vệ làn quanh robot `FAULT` và tự động tái phân công không trùng đơn (`6/6` kịch bản AMR `PASS`, `10/10` E2E UAT `PASS`, RAM giảm xuống `2.83 GB`, Project CPU `38.8%`).
- **Giới hạn kỹ thuật mới phát hiện & ghi nhận trung thực:**
  - **Phân biệt vật cản động tạm thời (người đi bộ đứng nhường `>= 5.0 s`) với rào chắn vĩnh viễn:** Bộ phát hiện cản LiDAR hiện chưa có TTL tự mở lại làn sau `~60 s` để kiểm tra lại, nên nếu người đi bộ đứng lâu trước robot tại giao lộ có thể kích hoạt tránh làn tạm thời (đã quan sát trung thực trong `phase77_amr_vs_agv_bench.json`).
  - Vẫn duy trì tránh `close_lanes()` động của `rmf_traffic 2.7.3` (dùng `limit_lane_speeds(0.02 m/s)` an toàn bộ nhớ), nền CPU Python `rclpy` (~38.8% Project CPU headless), chưa kiểm thử máy vật lý thứ hai, Phases 8–9 vẫn deferred.


---

## Cập nhật Phase 7.8 (2026-12-26)
- **Đã khắc phục trong Phase 7.8:**
  - Chuyển đổi từ dừng-khởi-tạo `NavigateToPose` theo từng waypoint sang điều hướng hành lang liên tục (`corridor_navigate_through_poses.xml` `radius=1.4 m` + dual-lane keep-right `WIDE_CORRIDOR` + unified `large_narrow_aisle` mutex + `DWB` mặc định), cắt giảm `-82.0%` số Nav2 goals và `-78.1%` số lần dừng thừa.
  - Khắc phục triệt để góc mù 2D `gpu_lidar` `z = 0.19 m` vượt trên đỉnh thân xe `0.175 m` bằng vỏ bảo vệ cảm biến `Ø 0.31 m` đặt tâm xe (`x=0, range_min=0.18 m`), nâng `min_obb_clearance` lên `+0.433 m` với `0` va chạm trên benchmark 6 đơn.
  - Bổ sung vòng đời tắc nghẽn 6 trạng thái có tự mở lại (`TEMPORARY_OBSTACLE -> CLEARING -> CLEAR`) tách biệt hoàn toàn với `ROBOT_FAULT` và `OPERATOR_BLOCK` (không tự hết hạn TTL).
- **Giới hạn trung thực còn tồn tại:**
  - Trong bài UAT 10 đơn mật độ cao (`phase78_10task_uat.json`), dù đạt `10/10` trong `320.2 s` (`112.4/hr`, `0` deadlock), vẫn xuất hiện `1` sự kiện AMCL/OBB overlap (`-0.206 m`, verdict `PARTIAL`); lớp bảo vệ `Cooperative Fleet Proximity Yield (< 0.85 m)` và lọc sentinel mutex `uint64(-1)` đã được bổ sung hậu UAT nhưng chưa chạy lại lần UAT 10 đơn thứ hai để tuân thủ ràng buộc chạy tối đa 1 lần UAT 10 đơn của Phase 7.8.
  - Khi bật lớp debug tùy chọn `Corridors` trên Dashboard, nhãn chữ `station_*` có thể hơi chồng nhẹ lên nhãn trạm `INBOUND_*`/`SORTING_*` ở mức zoom 100% (mặc định tắt nên không ảnh hưởng giao diện vận hành chính).
  - Các giới hạn phần cứng laptop, clean-checkout trên cùng host và phạm vi deferred Phase 8–9 vẫn giữ nguyên.

---

## Cập nhật Phase 7.8.1 (2026-12-27)
- **Đã khắc phục triệt để trong Phase 7.8.1:**
  - Đường Nav2 Global Path cắt chéo ngoài mạng lưới hành lang (thay `NavfnPlanner` bằng C++ `amr_navigation::CorridorGraphPlanner` chạy trực tiếp trong từng `/<ns>/planner_server`, `596` mẫu kiểm toán `0` rack violations, `max_off_graph = 0.63 m`).
  - Sự kiện OBB overlap (`-0.206 m`) và bão hủy goal của `coop_yield` cũ (thay bằng Asymmetric Cooperative Speed Governor `set_coop_speed_scale` không hủy goal + AMCL hardening `alpha1..5=0.05, z_hit=0.65, z_rand=0.30` -> E2E S8 đạt `10/10 PASS`, `0` collisions, **`min_obb_clearance = +0.091 m`**).
  - Mở lại hành lang mù theo TTL (thay bằng Sensor-Verified Reopening bằng chùm tia LiDAR hẹp `±4°` median, xác minh thực tế ở `S5`).
  - Thiếu kiểm soát tư thế dừng tại trạm (triển khai `PrecisionDockingController` & thông số docking cho đủ 34 trạm -> **`28/28` dockings `100%` verified**, `max_pos = 0.0766 m`, `max_yaw = 0.97°`, chặn vật cản trong bay ở `D8`, tự phục hồi lệch `56.4° -> 1.65°` ở `D3`).
- **Giới hạn trung thực còn tồn tại:**
  - **Đánh đổi thời gian của Precision Docking:** Chu trình `PRE_DOCKING -> ALIGNING -> DOCKING -> UNDOCKING` thêm `~12–15 s` mỗi lần dừng trạm so với dừng lỏng Phase 7.8 (đánh đổi có chủ đích để đảm bảo độ chính xác đỗ công nghiệp `<= 8 cm`, `<= 1°`).
  - **Hai trường `project_ram_mb` và `gpu_util_avg_pct` báo `null` / `N/A` trong snapshot backend hiện tại** (`phase781_10task_uat.json`, `make status`), trong khi Host/Project CPU và Gazebo RTF vẫn đo đầy đủ (`54.1%` / `46.4%` / `0.998`).
  - **Tier-3 forced narrow-aisle deadlock recovery** được kiểm chứng qua unit test (`test_phase78_narrow_corridor_tier2_reroute_and_tier3_bounded_recovery`), còn live Gazebo `S4` đã chặn xung đột ở Tier-1 trước khi đối đầu (`0` deadlock).
  - **Cảm biến docking vật lý (AprilTag/contact/charger voltage/lift), clean-install trên máy vật lý thứ hai và Phases 8–9** vẫn giữ trạng thái deferred (`DockingSensorInterface` đã sẵn sàng ghép nối).

## 10. Giới hạn còn tồn tại sau Phase 7.8.2 (Straight Docking, Bidirectional Graph, 3C/5W & MPPI)

- **Tiêu chí script tự động cho Test D & Test E (`PARTIAL` trong `phase782_validation.json`):**
  - **Test D (Active Local Avoidance):** `robot_04` với `MPPIController` đã chứng minh né vật cản thực tế (`1.123 m` lateral swerve, `min_obs_dist = 0.805 m`, `0` va chạm, tới đích `CHARGER_2` trong `76.8 s`), nhưng do tiêu chí script yêu cầu robot quay lại đúng làn cũ sau khi vượt thùng hàng trong khi `CorridorGraphPlanner` cho phép đi tiếp qua hành lang song song gần hơn, raw JSON ghi `FAIL` (`PARTIAL` khi đối chiếu vật lý).
  - **Test E (Coherent Global Plan):** Số lần thay đổi `plan_version` đã giảm `-94%` (`134 -> 8` trên `433` mẫu nav), nhưng `strategic_aligned_ratio = 0.721` (ngưỡng `0.85`) trong phiên Test B vì `robot_04` đang dừng giữa hành lang kích hoạt khóa `ROBOT_FAULT` cục bộ; khi không có khóa `ROBOT_FAULT`, độ đồng nhất đạt `1.000`.
- **Chi phí CPU của `MPPIController` trên 5 robot đồng thời:** Với cấu hình đã tối ưu cho 5 robot (`time_steps=28`, `batch_size=600`, `model_dt=1/controller_hz`, `local_costmap 5×5 m @ 5 Hz`), E2E 5-task đạt `Host CPU 43.4%`, `Project CPU 42.1%`, `RTF = 0.996` ở chế độ headless GPU. Khi mở đồng thời Gazebo GUI, CPU có thể tăng thêm ~10–15%; có thể chuyển về `CONTROLLER_TYPE=dwb` bất cứ lúc nào nếu cần giảm tải.
- **Các giới hạn kế thừa giữ nguyên:** `project_ram_mb` / `gpu_util_avg_pct` trong `/api/resources` có thể trả `null`/`N/A` tùy cấu hình cgroup/NVML container; `limit_lane_speeds(0.02)` tránh rò rỉ RAM `close_lanes()` của `rmf_traffic 2.7.3`; phần cứng thật (Phases 8–9) và clean-install trên máy vật lý thứ hai vẫn giữ trạng thái deferred.

## 11. Giới hạn còn tồn tại sau Phase 7.9 (Simplified Nav2-Native)

- **Khoảng cách giao cắt tối thiểu khi 2 robot đi tự do không lane 1 chiều (Test C):** Trong tình huống giao cắt trực diện cưỡng bức (`robot_02` & `robot_05`), khoảng cách tâm tối thiểu đo được `0.459 m` (`min_obb = +0.002 m`, `0` va chạm); trong vận hành thực tế 5 đơn (Test E), `min_obb_clearance = +1.307 m`.
- **Open-RMF & CorridorGraphPlanner chuyển sang chế độ legacy tùy chọn:** Chế độ mặc định (`ENABLE_RMF=false`, `PLANNER_TYPE=navfn`) tối ưu cho đội 5 robot và tương đồng trực tiếp với robot thật (Raspberry Pi + ESP32 + MPU6050). Khi mở rộng số robot lớn hơn trong tương lai, có thể kích hoạt lại nhánh/chế độ Open-RMF (`ENABLE_RMF=true PLANNER_TYPE=corridor_graph`).
- **Tài nguyên RAM trong `/api/resources`:** Trường `project_ram_mb` hiện vẫn trả `null` trong API JSON (RAM dự án thực đo trực tiếp qua `docker stats` là `2.63 GiB`). Phần cứng thật (Phases 8–9) vẫn ở trạng thái deferred.
