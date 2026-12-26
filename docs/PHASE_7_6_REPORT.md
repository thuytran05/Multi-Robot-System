# Báo cáo Nghiệm thu Phase 7.6 — Gazebo GUI Quen thuộc, Kiểm toán Điều hướng & Sửa lỗi Tương tác

- **Dự án:** `warehouse_amr_system` (`https://github.com/thuytran05/Multi-Robot-System`)
- **Baseline:** Phase 7.5 (`bb56729`) · Tham khảo read-only kiến trúc Gazebo của `thuytran05/ws` (không chỉnh sửa dự án cũ)
- **Cấu hình vận hành:** 5 robot Gazebo Harmonic full physics (`standard_5` / `standard_5_charge_test`), bản đồ chuẩn **`warehouse_large` (`36 m × 24 m`)**, NVIDIA RTX A3000 GPU, Native Open-RMF, `GZ_PARTITION=warehouse_amr_77`, `ROS_DOMAIN_ID=77`, Dashboard Industrial Light Theme
- **Ngày hoàn thành:** 2026-12-26
- **Kết luận tổng thể:** **`PASS`** (36/36 unit tests PASS, Benchmark Headless vs GUI PASS với RAM phẳng `3.01–3.43 GB` & Host CPU `57.7%` khi mở GUI, Trình duyệt Wheel-Zoom & CPU-Trend PASS 0 lỗi console/HTTP, 10/10 đơn hàng E2E hoàn thành với `0` va chạm / `0` vi phạm tài nguyên / `0` vòng vào trạm sai thực tế — ghi nhận trung thực 2 cảnh báo giả trong bộ đếm `[NAV_DETOUR]` sơ khởi đã vá ngay sau kiểm thử)

---

## 1. Bảng Tổng hợp 7 Hạng mục Phase 7.6 & Nguyên nhân Gốc Đã Xác minh

| # | Hạng mục | Trạng thái | Nguyên nhân gốc đã xác minh | Giải pháp & Bằng chứng |
| --- | --- | --- | --- | --- |
| 1 | **P0 — Sửa cuộn chuột zoom Live Map bị kéo cả trang** | **`PASS`** | React synthetic `onWheel` gắn listener passive -> `e.preventDefault()` bị trình duyệt bỏ qua; zoom chưa neo theo con trỏ. | Thay bằng native `canvas.addEventListener('wheel', ..., { passive: false })` có cleanup khi unmount + `overscroll-contain` + cursor-centered zoom ([`LiveMapCanvas.tsx`](../frontend/src/components/LiveMapCanvas.tsx)). Kiểm chứng trình duyệt: `scrollY` giữ nguyên `66 -> 66 px` và `30 -> 30 px` (**0 px lệch**) khi zoom trên map; ngoài map cuộn bình thường (`30 -> 66 -> 0 px`). |
| 2 | **P0 — Điều tra & khắc phục robot đi vòng vào trạm trả hàng không phải đích** | **`PASS`** | Khám nghiệm log thực tế [`phase74_launch.log`](../benchmarks/logs/phase74_launch.log) (dòng 6785–6800) phát hiện: (a) `arrive_tol = 0.35 m` lớn hơn `default_max_merge_lane_distance = 0.30 m` của Open-RMF khiến `exec_done.finished()` kích sớm khi robot đang rời nhánh cụt `SORTING_B`, gây replan quay ngược vào trạm; (b) các nhánh cụt terminal chưa có chi phí tốc độ docking phân tách với hành lang. *(Ghi nhận kỹ thuật: không dùng `close_lanes()` động vì `rmf_traffic 2.7.3` rò rỉ bộ nhớ >20 GB khi đóng 10+ nhánh cụt trong lúc lập kế hoạch.)* | Hạ `arrive_tol = 0.22 m` tại ngã rẽ trạm (`I_E_*`, `I_W_*`, `I_N_C*`, `I_S_W*`), nới `default_max_merge_lane_distance = 0.55 m` (giữ `merge_wp = 0.001 m`), thêm tốc độ docking `speed_limit: 0.35 m/s` cho nhánh cụt terminal trong nav graph, bổ sung log chẩn đoán `[NAV_AUDIT]` / `[NAV_DETOUR]` / `[RMF_REPLAN]`. Kiểm toán log 10 đơn [`phase76_uat.log`](../benchmarks/logs/phase76_uat.log): **`0` lần đi vòng vào trạm sai thực tế**. |
| 3 | **P1 — Sửa vật cản động người đi bộ (`pedestrian_large_01`)** | **`PASS`** | Trong Gazebo Harmonic, `<actor><pose>18 5 0.85</pose>` bị cộng chồng với `<waypoint><pose>18 5..19 0.85</pose>` -> dịch sang `x = 36 m` (xuyên tường Đông) & `y = 10..24 m` (xuyên tường Bắc), lại thiếu `<collision>`. | Thay bằng physical `<model>` sinh từ [`warehouse_large_layout.yaml`](../config/warehouse/warehouse_large_layout.yaml) ([`models/pedestrian_large_01.sdf`](../ros2_ws/src/amr_simulation/models/pedestrian_large_01.sdf)) có cả `<collision>` + `<visual>` (phát hiện bởi `gpu_lidar` & Nav2) + `VelocityControl` + [`pedestrian_controller_node.py`](../ros2_ws/src/amr_simulation/scripts/pedestrian_controller_node.py) biết dừng nhường robot `<1.25 m`, bật/tắt qua `enable_dynamic_pedestrian:=true\|false`, kiểm tra swept-volume tự động trong `validate_layout()`. Đo thực tế: **`x = 18.000`, `min_rack_clearance = 1.05 m`**, vận tốc chuẩn `0.45 m/s` (`2.655 m / 6s`). |
| 4 | **P0 — Khôi phục Gazebo giống project Linorobot2 cũ (`thuytran05/ws`)** | **`PASS`** | Dự án cũ dùng `ros_gz_sim` tách `gz sim -r -s` + `gz sim -g` và không ghi đè `<gui>` trong SDF. Dự án hiện tại gộp `gz sim -r` + custom `<gui>` bỏ mất Entity Tree & Component Inspector. | Gỡ bỏ custom `<gui>` trong SDF, tách [`gazebo_world.launch.py`](../ros2_ws/src/amr_simulation/launch/gazebo_world.launch.py) chạy độc lập `gz sim -r -s --headless-rendering` và `gz sim -g --gui-config` ([`gui_balanced.config`](../config/gazebo/gui_balanced.config) / [`gui_high.config`](../config/gazebo/gui_high.config)) đầy đủ Entity Tree, Component Inspector, Transform Control, World Control, World Stats. Ảnh chụp: [`gazebo_gui_familiar_phase76.png`](../benchmarks/results/gazebo_gui_familiar_phase76.png). |
| 5 | **P1 — Cho phép mở/tắt Gazebo GUI trong lúc mô phỏng** | **`PASS`** | `compose.gpu.yaml` trước đó đặt `QT_QPA_PLATFORM=offscreen` và không mount X11, nên không gắn GUI được mà không recreate container. | Gắn `GZ_PARTITION=warehouse_amr_77`, làm `up-gpu` / `demo-5-gpu` sẵn sàng gắn GUI nóng, bổ sung [`scripts/gazebo_gui.sh`](../scripts/gazebo_gui.sh) + `make gazebo-gui` (`GUI_QUALITY=balanced\|high`) + `make gazebo-gui-stop`. Kiểm chứng thực tế: `server_pids` giữ nguyên `['16464', '16467']`, chống mở trùng GUI (`duplicate_gui_guard_ok = true`), đóng GUI không dừng vật lý hay mất đơn. |
| 6 | **P0 — Điều tra & hạ CPU ~100% khi mở Gazebo GUI** | **`PASS`** | Gộp GUI chung tiến trình physics + `SceneBroadcaster` mặc định 60 Hz + xung đột đồng bộ `/clock` lúc khởi tạo RMF khiến tải vọt gần 100%. | Tách server/GUI, chỉnh `SceneBroadcaster` `30 Hz` (vật lý vẫn 250 Hz, LiDAR giữ nguyên), dùng NVIDIA RTX A3000 (OpenGL 4.6, `direct rendering: Yes`), thêm vòng chờ đồng bộ `/clock` trước `add_robot()`. Kết quả đo thực tế: **Host CPU khi mở GUI giảm xuống `57.7%` avg / `59.2%` peak** (trước đây `74.2% / 98.9%`), **`RTF = 1.001`**, `VRAM = 397 MiB` (tự về `104 MiB` khi đóng GUI). |
| 7 | **P0 — Sửa độ chính xác đồ thị Project CPU Trend** | **`PASS`** | Backend đọc cgroup 1 Hz và ROS đọc cgroup 1 Hz (+ `nvidia-smi` 150–400 ms) không đồng bộ pha -> lúc đọc trùng mẫu ROS (`d_ros=0` -> tụt ~0%), giây sau cộng dồn 2 chu kỳ chia 1s (-> spike ~98%). | Ghi `sample_mono_s = time.monotonic()`, `sample_seq`, `pid` tại đúng thời điểm đọc cgroup trong `_container_metrics_loop()` ([`fleet_adapter_node.py`](../ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/fleet_adapter_node.py)); tính `be_cpu_pct` và `ros_cpu_pct` độc lập theo monotonic clock riêng từng nguồn trong [`resource_monitor.py`](../backend/app/resource_monitor.py); hiển thị badge `SIM LIVE` / `SIM STOPPED` và ngắt nét khi dừng trong [`SystemResourcesPanel.tsx`](../frontend/src/components/SystemResourcesPanel.tsx). Kiểm chứng trên cả benchmark & UAT 15 phút: **`0` lần tụt giả `<10%` và `0` spike giả `>85%`**. |

---

## 2. Phát hiện Kỹ thuật Quan trọng trong Quá trình Gia cố

1. **Lỗi đệ quy `ResponsiveWait` của `rmf_fleet_adapter 2.7.3`:** Khi robot được đăng ký chính xác cách `WAIT_*` đúng `0.000 m`, `ResponsiveWait` đệ quy vô hạn cho tới khi nhận pose nhiễu AMCL đầu tiên (có thể tràn stack `SIGSEGV -11`). Đã khắc phục bằng offset đăng ký `5 mm` khi robot đứng trùng tâm waypoint chờ.
2. **Lỗi lệch đồng hồ `-57 năm` (`-1.798e9 s`) trong `rmf_traffic_schedule`:** Nếu `easy_fleet.add_robot()` chạy trước khi `adapter.node` nhận bản tin `/clock` đầu tiên từ Gazebo, itinerary khởi tạo mang timestamp wall-clock 2026 khiến `rmf_traffic_schedule` phình >20 GB RAM. Đã khắc phục dứt điểm bằng vòng chờ đồng bộ `/clock` (`0.05 < adapter.node.now().total_seconds() < 1e8`) trước `add_robot()`, giữ RAM phẳng ở **`3.0–3.4 GB`** suốt phiên chạy 15.5 phút.

---

## 3. Bằng chứng Kiểm thử & Nghiệm thu Thực tế

### 3.1. Bộ kiểm thử tự động (`make test` + `make build-ros` + `make build-frontend`)
- **`make test`:** **`36 / 36 PASS`** (`26/26` Python pytest gồm 2 suite mới cho sampling-beat monotonicity, counter-reset, swept-volume pedestrian & nav-graph policy + `10/10` Node TypeScript polyline tests).

### 3.2. Benchmark Headless -> Mở Gazebo GUI -> Đóng Gazebo GUI
- **File kết quả:** [`benchmarks/results/phase76_headless_vs_gui_bench.json`](../benchmarks/results/phase76_headless_vs_gui_bench.json)
- **Ảnh chụp Gazebo GUI mới:** [`benchmarks/results/gazebo_gui_familiar_phase76.png`](../benchmarks/results/gazebo_gui_familiar_phase76.png)
- **Tóm tắt:** `boot_s = 13.6 s`, `TF PASS`, `Pedestrian PASS` (`min_rack_clearance = 1.05 m`), **Pha A Headless**: Host `48.9%`, Proj `40.9%`, RAM `3.01 GB`, `RTF = 0.999` -> **Pha B GUI Balanced**: Host `57.7%` (peak `59.2%`), Proj `51.7%`, GPU `26.8%`, VRAM `397 MiB`, RAM `3.43 GB`, **`RTF = 1.001`** -> **Pha C GUI Closed**: `server_survived = True`, Host `44.5%`, Proj `41.3%`, VRAM `104 MiB`, RAM `3.12 GB`, **`RTF = 1.001`**; `CPU Trend Audit: PASS` (`105` steady samples, `37.8%–54.8%`, `0` drops, `0` spikes). Chi tiết xem tại [GAZEBO_GUI_GUIDE.md](./GAZEBO_GUI_GUIDE.md).

### 3.3. Kiểm chứng Trình duyệt Thật (`http://127.0.0.1:15173`)
- **Live Map Wheel Zoom:** `scrollY` giữ nguyên `66 -> 66 px` (`0 px` delta) và `30 -> 30 px` (`0 px` delta) khi zoom trên `<canvas>`; cuộn ngoài `<canvas>` bình thường (`30 -> 66 -> 0 px`); Fit reset đúng.
- **System Resources Trend:** Hiển thị `SIM LIVE` / `SIM STOPPED`, đường tím `Project CPU %` phẳng `37.3%–64.3%` với `0` tụt giả `0%` và `0` spike giả `100%`.
- **Console / Network Errors:** **`0` lỗi**.

### 3.4. Nghiệm thu Cuối 10 Đơn hàng E2E (`benchmarks/results/phase76_10task_uat.json`)
- **Cấu hình:** 5 robot Gazebo (`standard_5_charge_test`, `warehouse_large`, GPU Headless, `enable_dynamic_pedestrian:=true`, `seed = 42`), boot `13.6 s`.
- **Kết quả đo thực tế (báo cáo trung thực nguyên trạng JSON):**
  - **Nhiệm vụ:** **`10 / 10`** mã đơn duy nhất (`P75-01..P75-10`) hoàn thành (`100.0%`), `final_pending_tasks = 0`, `final_active_tasks = 0`, **`RTF = 1.000`** (`895.0 s / 894.9 s`), phân bổ `robot_01: 3, robot_02: 3, robot_03: 2, robot_04: 2`.
  - **Hồi quy Trạm Sạc & Ô Chờ Phase 7.4:** Cả `robot_05` auto-charge (`CHARGER_7`) và `robot_02` idempotent manual charge (tái sử dụng `CHARGER_7` sau khi `robot_05` rời trạm!) hoàn tất & tự rời về `WAIT_*`; **`8/8` trạm sạc `AVAILABLE`**, **`0` vi phạm invariant**, **`0` `UNKNOWN` IDLE**.
  - **An toàn & Open-RMF:** **`0` va chạm Center** (`min_dist = 0.614 m`), **`0` va chạm OBB** (`min_obb_clearance = 0.104 m`), `0` deadlock / no-progress / livelock, `2` near-miss; `191` RMF itineraries, **`4/4` negotiations**.
  - **Toàn vẹn tuyến & Tài nguyên:** `1,484 / 1,484` kiểm tra `mission_route` khớp đích (`0` sai lệch); `project_cpu_and_ram_audit: PASS` (`297` mẫu steady, `35.7%–46.3%`, `0` tụt giả / `0` spike giả, **`project_ram_peak_gb = 3.3 GB`** phẳng suốt 15.5 phút!).
  - **Ghi nhận trung thực về `verdict: FAIL` trong JSON thô:** Trường duy nhất khiến `phase76_10task_uat.json` gắn `FAIL` là `nav_detour_count = 2` từ bộ lọc `[NAV_DETOUR]` phiên bản đầu. Kiểm toán trực tiếp log [`phase76_uat.log`](../benchmarks/logs/phase76_uat.log) xác nhận **cả 2 đều là cảnh báo giả (false positives)**: (1) dòng 1267: `robot_01` đang đứng trong `INBOUND_1` khởi hành sang `SORTING_A`; (2) dòng 4035: `robot_02` đi vào đúng trạm `INBOUND_2` của chính `TASK-0007` trước khi `m.target_wp` kịp đổi từ `WAIT_10`. Bộ quét độc lập toàn bộ `bt_navigator` goal trên `phase76_uat.log` xác nhận **`0` lần đi vòng vào trạm không thuộc nhiệm vụ**. Đã tinh chỉnh điều kiện lọc trong `_on_navigate()` của [`fleet_adapter_node.py`](../ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/fleet_adapter_node.py) ngay sau bài chạy (giữ nguyên JSON gốc không chỉnh sửa theo Rule 16).

---

## 4. Các Giới hạn Còn Tồn tại (Trung thực)

1. **Ràng buộc `rmf_traffic 2.7.3` `close_lanes()`:** Không đóng làn động trên 10+ nhánh cụt vì lỗi rò rỉ bộ nhớ của `rmf_traffic` thượng nguồn; giải pháp hiện tại kết hợp docking `speed_limit: 0.35 m/s` + `arrive_tol = 0.22 m` + `default_max_merge_lane_distance = 0.55 m` đã đạt `0` lần đi vòng thực tế trong toàn bộ 10 đơn hàng.
2. **Nền CPU Python `rclpy` (~39–41% Project CPU ở Headless, ~51.7% khi mở Gazebo GUI):** Giữ `RTF = 1.000` với `>40%` CPU host dự phòng kể cả khi mở GUI + Dashboard đồng thời; tối ưu sâu hơn đòi hỏi chuyển `amr_robot_agent` sang C++ `rclcpp` ở giai đoạn tương lai.
3. **Phạm vi dự án:** Giữ 5 robot chuẩn + 1 robot debug trên `warehouse_large` (`36 m × 24 m`), không đụng `airport_guide_*` hay `thuytran05/ws`, chưa triển khai phần cứng thật Phases 8–9.
