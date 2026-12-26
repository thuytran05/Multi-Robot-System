# Báo cáo Profiling Hiệu năng Runtime & Điều tra Mức sử dụng CPU (Phase 7.5)

> **Nguyên tắc Evidence-Based Reporting:** Toàn bộ số liệu trong báo cáo này được đo trực tiếp trên cùng máy **ThinkPad P15 Gen 2** (`Intel Core i7-11850H 8C/16T`, `31 GiB RAM`, `NVIDIA RTX A3000 Laptop GPU 6 GiB`), cùng cấu hình `standard_5` + `warehouse_large` (`36 m × 24 m`) + NVIDIA GPU Headless EGL + `seed = 42`, lưu trong các file JSON đối chứng:
> - Phase 7.3 baseline (`94f5eee`): [`benchmarks/results/phase73_cpu_profile_and_bench.json`](../benchmarks/results/phase73_cpu_profile_and_bench.json)
> - Phase 7.4 baseline trước tối ưu (`d4d8aa3`): [`benchmarks/results/phase75_cpu_before.json`](../benchmarks/results/phase75_cpu_before.json)
> - Phase 7.5 sau tối ưu: [`benchmarks/results/phase75_cpu_after.json`](../benchmarks/results/phase75_cpu_after.json)
> - Script benchmark đối chứng: [`scripts/run_phase75_cpu_benchmark.py`](../scripts/run_phase75_cpu_benchmark.py)

---

## 1. Trả lời Câu hỏi Cốt lõi: Vì sao Người dùng Quan sát CPU ~50% thay vì ~35%?

Phân tích thực nghiệm từ 3 mốc (Phase 7.3 `94f5eee`, Phase 7.4 `d4d8aa3` và Phase 7.5) khẳng định **3 kết luận khoa học rõ ràng**:

1. **Phase 7.4 (`StationResourceManager` + 2D OBB SAT + `vicinity=0.50 m` + `inflation=0.42 m`) KHÔNG gây tăng CPU (Zero Regression):**
   - Trong Phase 7.3 (`94f5eee`), tổng CPU riêng của các process dự án khi 5 robot vận chuyển là **`41.5%` quy đổi 16 luồng** (`fleet_adapter_easy_rmf = 40.6%` core).
   - Trong Phase 7.4 (`d4d8aa3`, đo lại bằng `phase75_cpu_before.json`), tổng CPU riêng của dự án khi vận chuyển là **`41.6%` (`+0.1 pp`)**, và `fleet_adapter_easy_rmf = 40.2%` core (`-0.4%` core).
2. **Nguyên nhân trực tiếp khiến Dashboard cũ hiển thị ~50% CPU:**
   - Trước Phase 7.5, `backend/app/ros_bridge.py` gọi `psutil.cpu_percent(interval=None)` trong mỗi lượt `get_snapshot()` (10 Hz WebSocket + REST). Hàm này đo **tổng CPU toàn máy host (Host CPU)** chứ **không phải** CPU riêng của dự án Docker `warehouse_amr_system`.
   - Khi trên host có các tiến trình khác hoạt động song song (desktop X11/Wayland, trình duyệt mở Dashboard, IDE/agent, `airport_guide_backend`, `airport_guide_frontend`), tải nền host thêm **`+8% đến +12%`**, đẩy con số hiển thị từ **`38.3–41.6%` (Project CPU thực)** lên **`46.6–53.5%` (Host CPU)** — đúng hiện tượng người dùng quan sát thấy!
3. **Nền CPU cố định ~38.3% của riêng dự án ngay cả khi IDLE (5 robot đứng yên):**
   - Bằng chứng rõ nhất nằm ở `wms_task_node` (1 node Python duy nhất, Auto WMS đang `OFF`, timer chỉ 12 giây, gần như không làm bất kỳ tác vụ logic nào) nhưng vẫn tiêu thụ **`15.7–16.5%` của 1 core** liên tục!
   - Nguyên nhân: Gazebo Harmonic phát `/clock` ở **`250 Hz`** (`max_step_size = 0.004 s` trong `warehouse_large.sdf` để giữ độ chính xác vật lý). Mọi node Python `rclpy` bật `use_sim_time:=true` phải đánh thức executor DDS **250 lần/giây**, cộng thêm 5 node `amr_robot_agent` mỗi node subscribe `/tf` toàn đội (`~40%` core/robot × 5 = **`191–205%` core**, tương đương `12.0–12.8%` CPU toàn máy).

---

## 2. Kết quả Benchmark Đối chứng Trước & Sau Tối ưu Phase 7.5

Cùng điều kiện đo: `standard_5`, `warehouse_large` (`36 m × 24 m`), NVIDIA GPU Headless EGL, `seed = 42`, warm-up 15 s, đo riêng pha **IDLE (30 s)** và **ACTIVE (90 s, 6 đơn hàng đồng thời)**, giữ nguyên **100% tham số an toàn Phase 7.4** (`vicinity = 0.50 m`, `inflation_radius = 0.42 m`, OBB physical occupancy check, `RTF ~ 1.000`).

### 2.1. Tổng quan Cấp Hệ thống (Host vs Project cgroup v2)

| Chỉ số | IDLE — Trước (`d4d8aa3`) | IDLE — Sau (Phase 7.5) | ACTIVE — Trước (`d4d8aa3`) | ACTIVE — Sau (Phase 7.5) | Chênh lệch / Ghi chú |
| --- | ---: | ---: | ---: | ---: | --- |
| **Gazebo RTF** | `1.001` | `0.999` | `0.999` | **`1.000`** | Bảo toàn mô phỏng thời gian thực 1:1 |
| **Project CPU Avg** *(cgroup `amr_ros`+`amr_backend`)* | `38.3%` | `38.5%` | `41.6%` | `41.6%` | Ổn định; không tăng dù thêm route builder & 1 Hz sampler |
| **Project CPU Peak** *(cgroup)* | `39.6%` | **`39.3%`** | `46.8%` | **`45.6%`** | **-1.2 pp** peak ACTIVE |
| **Host CPU Avg** *(toàn máy 16T)* | `46.6%` | `50.0%` | `49.6%` | `53.5%` | Biến thiên bởi tải nền ngoài Docker (+3.5–3.9 pp) |
| **Host CPU Peak** *(toàn máy 16T)* | `51.3%` | `51.4%` | `68.1%` | **`58.0%`** | **-10.1 pp** giảm spike trên host |
| **Project RAM Avg** *(cgroup)* | `2.44 GB` | **`2.43 GB`** | `2.56 GB` | **`2.54 GB`** | Giảm nhẹ `-10 đến -20 MB`, không rò rỉ |
| **NVIDIA GPU Util / VRAM** | `4.6% / 104 MiB` | `4.1% / 104 MiB` | `4.3% / 104 MiB` | `2.0% / 104 MiB` | Ổn định 104 MiB VRAM |
| **REST Snapshot Size Avg** | `41,340 B` | **`29,669 B`** | `48,390 B` | **`38,380 B`** | **-28.2% IDLE / -20.7% ACTIVE** |
| **WebSocket 10 Hz Frame Size** | ~48 KB × 10 Hz | **~16–19 KB (9/10 frames)** | ~48 KB × 10 Hz | **~18–22 KB (9/10 frames)** | Lược bỏ `events`/`throughput_history` lặp lại ở 9/10 tick |
| **Backend Uvicorn CPU** | `3.8%` core | **`3.0%` core** | `3.8%` core | **`2.6%` core** | **-21.1% IDLE / -31.6% ACTIVE** |
| **Collisions (Center / OBB)** | `0 / 0` | `0 / 0` | `0 / 0` | `0 / 0` | Bảo toàn an toàn tuyệt đối |

### 2.2. Phân rã CPU & RSS Chi tiết 17 Thành phần (Pha ACTIVE, 5 Robot Vận chuyển)

| Thành phần | Số process | CPU Core Avg — Trước (`d4d8aa3`) | CPU Core Avg — Sau (Phase 7.5) | Quy đổi % Máy 16T (Sau) | RSS Avg (MB) |
| --- | ---: | ---: | ---: | ---: | ---: |
| `robot_agent` *(5 × Python rclpy + `/tf` + `/clock`)* | 5 | `199.6%` | `205.0%` | `12.81%` | `445.1` |
| `gz_sim_server` *(Gazebo Harmonic Physics + GPU LiDAR)* | 2 | `54.4%` | `54.1%` | `3.38%` | `847.5` |
| `nav2_lifecycle_and_map` | 12 | `51.8%` | `52.4%` | `3.28%` | `471.7` |
| `fleet_adapter_easy_rmf` *(Open-RMF + ResourceMgr + RouteBuilder)* | 1 | `40.2%` | `41.1%` | `2.57%` | `143.0` |
| `nav2_bt_navigator` | 5 | `36.6%` | `36.1%` | `2.26%` | `316.1` |
| `nav2_planner_server` | 5 | `34.5%` | `35.5%` | `2.22%` | `290.7` |
| `nav2_controller_server` | 5 | `34.3%` | `34.2%` | `2.14%` | `243.5` |
| `ros_gz_bridge` | 6 | `33.1%` | `32.6%` | `2.04%` | `340.7` |
| `nav2_behavior_server` | 5 | `29.9%` | `30.3%` | `1.89%` | `222.1` |
| `amcl` | 5 | `28.9%` | `28.9%` | `1.81%` | `245.6` |
| `ekf_localization` | 5 | `26.7%` | `27.0%` | `1.69%` | `202.3` |
| `nav2_smoother_server` | 5 | `26.5%` | `26.9%` | `1.68%` | `222.2` |
| `nav2_velocity_smoother` | 5 | `18.7%` | `19.2%` | `1.20%` | `177.9` |
| `wms_task_node` *(Python idle — chỉ `/clock` 250 Hz)* | 1 | `15.8%` | `15.7%` | `0.98%` | `74.0` |
| `robot_state_publisher` | 5 | `14.7%` | `14.9%` | `0.93%` | `179.0` |
| `open_rmf_core` *(schedule + blockade + dispatcher + mutex)* | 4 | `11.1%` | `11.0%` | `0.69%` | `180.2` |
| `backend_uvicorn` *(FastAPI + 10 Hz WS + 1 Hz ResourceMonitor)* | 1 | `3.8%` | **`2.6%`** | **`0.16%`** | **`108.9`** |

---

## 3. Các Tối ưu Runtime Đã Triển khai (Không Giảm Độ Chính xác hay An toàn)

1. **Broad-phase AABB Filtering trước 4-Axis OBB SAT (`resource_manager.py`):**
   - Trước khi chạy kiểm tra giao nhau 4 trục OBB SAT giữa 5 robot × 20 trạm (`8` charger + `12` wait bay), lọc sơ bộ bằng bán kính bao chặt (`|dx| > 1.25 m || |dy| > 1.25 m`, đủ an toàn bao phủ cả ngưỡng thoát hysteresis `0.25 m` + nửa đường chéo robot + nửa đường chéo trạm). Loại bỏ >90% phép chiếu trục dư thừa mà **không thay đổi dù 0.001 m** kết quả OBB SAT.
2. **Tái sử dụng Resource Reconcile trong cùng Control Tick (`fleet_adapter_node.py`):**
   - Gọi `_reconcile_resources()` đúng **1 lần/tick** trong `_fleet_tick()`, dùng chung kết quả cho kiểm tra sạc, phân công và giải phóng ô chờ.
3. **Cache Full Mission-Leg Route Preview theo Fingerprint (`fleet_adapter_node.py` + `route_planner.py`):**
   - Lưu cache theo khóa `(current_wp, target_wp, rmf_itinerary_seq, blocked_zones_tuple)` thay vì chạy lại Dijkstra cho toàn bộ robot ở mọi tick 10 Hz.
4. **Tách Hoàn toàn System Resource Monitoring 1 Hz khỏi WebSocket Telemetry 10 Hz (`backend/app/resource_monitor.py`, `ros_bridge.py`, `main.py`):**
   - Gỡ bỏ hoàn toàn `psutil.cpu_percent()` khỏi đường dẫn 10 Hz WebSocket và REST `get_snapshot()`.
   - Chạy thread nền cố định **1 Hz** đọc Host CPU/RAM (`psutil`), Project CPU/RAM (cgroup v2 `/sys/fs/cgroup/cpu.stat` + `memory.current` của cả `warehouse_amr_backend` và `warehouse_amr_ros`), GPU Util/VRAM (`nvidia-smi` cache 0.5 Hz bên trong `amr_ros`), và Gazebo RTF (`Δsim / Δwall`), lưu trong ring buffer giới hạn **`1800` mẫu (30 phút)** — không rò rỉ RAM khi chạy dài hạn.
5. **Giảm Dữ liệu Lặp lại ở Snapshot 10 Hz & TrafficState ROS:**
   - Gửi compact JSON (`separators=(",", ":")`), chỉ gửi `events[-25:]` khi `events_seq` tăng (hoặc đồng bộ 1 Hz), hạ `TrafficState` ROS topic về 2 Hz, lược bỏ `events`/`throughput_history` không đổi trên 9/10 khung hình WebSocket 10 Hz (client giữ cache từ khung đồng bộ) -> giảm **`-20.7%` đến `-28.2%` REST snapshot** và **`-31.6%` CPU `backend_uvicorn`**.
6. **Tối ưu Idle Keepalive trên `amr_robot_agent` (`robot_agent_node.py`):**
   - Khi robot thực sự đứng yên `IDLE` (không mang lệnh di chuyển và không ở trạng thái dừng khẩn cấp), giữ `cmd_vel` 0 ở 2 Hz thay vì 20 Hz, vẫn giữ đủ **20 Hz** lập tức ngay khi có lệnh di chuyển/Nav2/safety-stop và giữ telemetry **10 Hz**.

---

## 4. Giới hạn Kiến trúc & Lộ trình Tối ưu Sâu hơn (Trung thực)

Nếu trong tương lai muốn hạ Project CPU 5 robot từ `~41.6%` xuống dưới `~25%` mà **không** giảm tần số bước vật lý Gazebo (`250 Hz`), điểm nghẽn duy nhất còn lại đã được chứng minh bằng số liệu ở Bảng 2.2 là **tầng Python `rclpy`**:
- **`5 × amr_robot_agent` (`205.0%` core = `12.81%` máy 16T)** và **`wms_task_node` (`15.7%` core)** + **`fleet_adapter_easy_rmf` (`41.1%` core)** chiếm tổng cộng **`261.8%` core (`~39%` tổng CPU của toàn dự án)** chủ yếu do xử lý callback `/clock` 250 Hz và `/tf` trong Python.
- **Lộ trình khả thi cho phiên bản sau:**
  1. Viết lại `amr_robot_agent` bằng **C++ `rclcpp`** (dự kiến giảm từ `~205%` core xuống `~25–35%` core, tiết kiệm `~10–11%` CPU toàn máy mà vẫn giữ nguyên 100% tần số vật lý và an toàn).
  2. Gộp các node Nav2 thành `rclcpp_components` container theo từng robot (giảm overhead DDS inter-process & RSS ~400–600 MB).
- Ở quy mô chuẩn **5 robot** hiện tại, Project CPU **`41.6%`** tại **`RTF = 1.000`** vẫn dư hơn **`58%` CPU dự phòng** trên ThinkPad P15 Gen 2, nên việc giữ `amr_robot_agent` bằng Python hoàn toàn an toàn và dễ bảo trì cho giai đoạn hiện tại.
