# Báo cáo Nghiệm thu Phase 7.5 — Hoàn thiện Giao diện Light Theme, Tuyến đường Toàn Hành trình & Tối ưu Hiệu năng Runtime

- **Dự án:** `warehouse_amr_system` (`https://github.com/thuytran05/Multi-Robot-System`)
- **Baseline:** Phase 7.4 (`d4d8aa3`)
- **Cấu hình vận hành:** 5 robot Gazebo Harmonic full physics (`standard_5` / `standard_5_charge_test`), bản đồ chuẩn **`warehouse_large` (`36 m × 24 m`)**, NVIDIA RTX A3000 GPU Headless EGL, Native Open-RMF (`EasyFullControl` + `rmf_traffic_schedule` + `rmf_traffic_blockade` + `mutex_group_supervisor` + `rmf_task_dispatcher`)
- **Ngày hoàn thành:** 2026-12-26
- **Kết luận tổng thể:** **`PASS`** (34/34 unit tests PASS, Benchmark CPU Trước/Sau có đối chứng, 10/10 đơn hàng E2E UAT PASS, Kiểm chứng trực quan trình duyệt Light Theme PASS với 0 lỗi console/HTTP)

---

## 1. Tóm tắt 5 Hạng mục Đã Triển khai

| # | Hạng mục | Trạng thái | Tóm tắt kỹ thuật & Bằng chứng |
| --- | --- | --- | --- |
| 1 | **P0 — RMF Planned Route toàn giai đoạn nhiệm vụ** | **`PASS`** | Tạo [`route_planner.py`](../ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/route_planner.py) (`build_mission_leg_route()`); tách riêng `mission_route`, `mission_route_seq`, `mission_route_source`, `mission_destination_xy` và `current_nav_goal_xy`; giữ `nav2_path` độc lập. Kiểm chứng **`1,477 / 1,477`** mẫu điều hướng (`pickup_inbound: 530`, `dropoff_sorting: 624`, `charger: 108`, `wait_bay: 215`) có **`0` lần lệch đích cuối**. |
| 2 | **P1 — Thiết kế lại Dashboard Industrial Light Theme** | **`PASS`** | Thống nhất design tokens tại [`frontend/src/index.css`](../frontend/src/index.css) và [`frontend/src/utils/themeTokens.ts`](../frontend/src/utils/themeTokens.ts) (`#F1F5F9`, `#FFFFFF`, `#0F172A`, `#64748B`, `#E2E8F0`, `#2563EB`, `#CBD5E1`, `#94A3B8`) cho cả 9 trang React lẫn Live Map Canvas 2D + bảng màu robot tương phản cao trên nền sáng. |
| 3 | **P1 — Chuẩn hóa Màu Trạm Kho & 6 Trạng thái Trạm Sạc** | **`PASS`** | `INBOUND` xanh dương (`#2563EB`), `SORTING` xanh lá (`#16A34A`), `CHARGER` cam vàng (`#D97706` + `⚡` cố định mọi trạng thái — tuyệt đối không dùng xanh lá khi `AVAILABLE`), `WAIT` xám (`#64748B`). Giữ nguyên 100% logic `StationResourceManager`. |
| 4 | **P1 — Tách System Resource Monitoring 1 Hz & Biểu đồ Trend** | **`PASS`** | Tạo [`backend/app/resource_monitor.py`](../backend/app/resource_monitor.py) (thread nền 1 Hz, cgroup v2 Project CPU/RAM vs Host CPU/RAM, GPU/VRAM, Gazebo RTF, ring buffer 1800 mẫu = 30 phút), endpoint `GET /api/resources?window_min=5\|15\|30`, và [`SystemResourcesPanel.tsx`](../frontend/src/components/SystemResourcesPanel.tsx) (10s rolling avg + raw peak + biểu đồ SVG cố định `0–100%`). |
| 5 | **P0 — Điều tra CPU tăng & Profiling Trước/Sau đối chứng** | **`PASS`** | Chứng minh Phase 7.4 **không gây regression** (`41.5% -> 41.6%` Project CPU); giải thích minh bạch nguồn gốc ~50% là **Host CPU** (gồm tải nền ngoài Docker). Tối ưu broad-phase AABB, single reconcile/tick, route cache, compact WS frames -> giảm **`-20.7%` đến `-28.2%` snapshot size**, **`-31.6%` CPU `backend_uvicorn`**, **`-10.1 pp` Host CPU peak** tại **`RTF = 1.000`**. Chi tiết tại [RUNTIME_PERFORMANCE_PROFILING.md](./RUNTIME_PERFORMANCE_PROFILING.md). |

---

## 2. Danh sách File Thay đổi Chính

- **ROS 2 Fleet Adapter & Robot Agent:**
  - [`ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/route_planner.py`](../ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/route_planner.py) *(mới)* — Xây dựng tuyến đường toàn giai đoạn (`rmf_itinerary` / `rmf_itinerary_plus_graph` / `graph_preview`) không gộp 2 chặng pickup+dropoff và không cắt xuyên kệ.
  - [`ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/fleet_adapter_node.py`](../ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/fleet_adapter_node.py) — Xuất đầy đủ `mission_route*`, cache tuyến theo fingerprint, single `_reconcile_resources()`/tick, background 1 Hz cgroup/GPU metrics, compact event sync.
  - [`ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/resource_manager.py`](../ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/resource_manager.py) — Thêm bộ lọc broad-phase AABB (`1.25 m`) trước 4-axis OBB SAT (giữ nguyên 100% độ chính xác & hysteresis `0.15 m / 0.25 m`).
  - [`ros2_ws/src/amr_robot_agent/amr_robot_agent/robot_agent_node.py`](../ros2_ws/src/amr_robot_agent/amr_robot_agent/robot_agent_node.py) — Hạ `cmd_vel` 0 keepalive khi đứng yên `IDLE` về 2 Hz (giữ nguyên 20 Hz khi di chuyển/phanh và 10 Hz telemetry).
- **Backend FastAPI:**
  - [`backend/app/resource_monitor.py`](../backend/app/resource_monitor.py) *(mới)* — `SystemResourceMonitor` 1 Hz tách biệt hoàn toàn khỏi 10 Hz WebSocket.
  - [`backend/app/ros_bridge.py`](../backend/app/ros_bridge.py) & [`backend/app/main.py`](../backend/app/main.py) — Gỡ bỏ mọi lời gọi `psutil` trong `get_snapshot()`, thêm `GET /api/resources?window_min=5|15|30`, khung WS gọn lược bỏ dữ liệu lặp lại ở 9/10 tick.
- **Frontend React/TypeScript & Canvas 2D:**
  - [`frontend/src/index.css`](../frontend/src/index.css), [`frontend/src/utils/themeTokens.ts`](../frontend/src/utils/themeTokens.ts) *(mới)*, [`frontend/src/utils/robotPalette.ts`](../frontend/src/utils/robotPalette.ts) — Design tokens Industrial Light Theme, màu trạm chuẩn hóa, bảng màu 20 robot tương phản cao.
  - [`frontend/src/components/SystemResourcesPanel.tsx`](../frontend/src/components/SystemResourcesPanel.tsx) *(mới)* — Thẻ System Resources 1 Hz + biểu đồ trend SVG `0–100%` (`5m/15m/30m`).
  - [`frontend/src/components/LiveMapCanvas.tsx`](../frontend/src/components/LiveMapCanvas.tsx), [`frontend/src/App.tsx`](../frontend/src/App.tsx), [`frontend/src/hooks/useFleetStream.ts`](../frontend/src/hooks/useFleetStream.ts), [`frontend/src/types.ts`](../frontend/src/types.ts), [`frontend/src/api.ts`](../frontend/src/api.ts).
- **Kiểm thử & Benchmark:**
  - [`tests/test_route_and_resources.py`](../tests/test_route_and_resources.py) *(mới)*, [`frontend/src/utils/pathProjection.test.ts`](../frontend/src/utils/pathProjection.test.ts), [`scripts/run_phase75_cpu_benchmark.py`](../scripts/run_phase75_cpu_benchmark.py) *(mới)*, [`scripts/run_phase75_uat.py`](../scripts/run_phase75_uat.py) *(mới)*.

---

## 3. Bằng chứng Kiểm thử Thực tế

### 3.1. Bộ kiểm thử tự động (`make test` + `make build-ros` + `make build-frontend`)
- **`make build-ros`:** 10/10 packages build sạch (`2.10 s`).
- **`make build-frontend`:** `tsc --noEmit && vite build` **`PASS`**.
- **`make test`:** **`34 / 34 PASS`** (`24/24` Python pytest gồm 4 suite mới cho `build_mission_leg_route` & `SystemResourceMonitor` + `10/10` Node TypeScript tests cho `pathProjection.ts`).

### 3.2. Nghiệm thu 10 Đơn hàng E2E + Hồi quy Trạm Sạc & Toàn vẹn Tuyến đường
- **File kết quả:** [`benchmarks/results/phase75_10task_uat.json`](../benchmarks/results/phase75_10task_uat.json) — **`verdict: PASS`**
- **Điều kiện:** 5 robot Gazebo Harmonic full physics (`standard_5_charge_test`, `warehouse_large` `36 m × 24 m`, GPU Headless EGL, `seed = 42`), boot `13.6 s`, `validate_tf.py` **`PASS`**.
- **Kết quả đo thực tế:**
  - **Nhiệm vụ:** Chính xác **`10 / 10`** mã đơn duy nhất (`P75-01..P75-10`) hoàn thành (`100.0%`), `final_pending_tasks = 0`, `final_active_tasks = 0`, thời gian `671.2 s` wall / `670.9 s` sim (**`RTF = 1.000`**).
  - **Phân bổ robot:** `robot_01: 3`, `robot_02: 2`, `robot_03: 2`, `robot_04: 3` (`robot_05` hoàn tất chu kỳ auto-charge `18% -> 95%` tại `CHARGER_7` rồi rời về `WAIT_12`; `robot_02` hoàn tất chu kỳ manual `send_to_charger` có kiểm tra idempotency `2×` tại `CHARGER_8` rồi rời về `WAIT_10`).
  - **Toàn vẹn tuyến đường Phase 7.5:** **`1,477 / 1,477`** kiểm tra `mission_route` khớp `mission_destination_xy` (`0` sai lệch), đầy đủ 4 chặng (`pickup_inbound: 530`, `dropoff_sorting: 624`, `charger: 108`, `wait_bay: 215`), `nav2_path_live_samples = 1,496`.
  - **Hồi quy tài nguyên & an toàn Phase 7.4:** **`8 / 8` trạm sạc `AVAILABLE`** sau drain, **`0` vi phạm invariant**, **`0` `UNKNOWN` IDLE**, **`0` va chạm Center** (`min_dist = 0.599 m`), **`0` va chạm OBB** (`min_obb_clearance = 0.173 m`), `0` deadlock, `0` no-progress, `0` livelock, `1` near-miss; Native Open-RMF `5` participants, `232` itineraries, **`4 / 4` negotiations**.
  - **System Resource Monitor 1 Hz:** `701` mẫu trong cửa sổ 30 phút (`host_cpu_avg = 55.0%`, `project_cpu_avg = 44.3%`, `gpu_util_avg = 3.8%`, `VRAM = 104 MiB`, `gazebo_rtf = 0.999`).

### 3.3. Kiểm chứng Trực quan Dashboard Light Theme trên Trình duyệt Thật
- **Ảnh bằng chứng thực tế:** [`benchmarks/results/dashboard_phase75_light_theme.png`](../benchmarks/results/dashboard_phase75_light_theme.png)
- **Xác minh thực tế tại `http://127.0.0.1:15173`:**
  - Toàn bộ giao diện Light Theme sắc nét trên `Overview`, `Charging Management`, `Analytics`, `Live Map`; **0 lỗi console**, **0 lỗi HTTP/WebSocket**.
  - Màu trạm phân biệt trực quan rõ ràng: `INBOUND` xanh dương, `SORTING` xanh lá, `CHARGER` cam vàng + `⚡` (`CHARGER_7` hiển thị `RESERVED` viền xanh dương cho `robot_01`, 7 trạm trống còn lại màu cam vàng nhạt không nhầm lẫn với Sorting), `WAIT` xám.
  - Các tuyến **RMF Planned** nét đứt chạy trọn hành trình đến đúng vòng tâm đích (`robot_03 → INBOUND_5`, `robot_04 → SORTING_D`, `robot_05 → SORTING_A`, `robot_01 → CHARGER_7`); `Nav2 Path` bật/tắt độc lập; Selected Robot Inspector hiển thị rõ `Mission Dest`, `Route Source` và `Diagnostic Reason`.
  - `System Resources` trên `Overview` và `Analytics` hiển thị đầy đủ Host CPU, Project CPU, RAM, GPU/VRAM, Gazebo RTF cùng biểu đồ SVG trục Y cố định `0–100%` (`5m / 15m / 30m`).

---

## 4. Các Giới hạn Còn Tồn tại (Trung thực)

1. **Nền CPU cố định ~38.5–41.6% Project CPU của Python `rclpy` ở 250 Hz `/clock`:** Đã chứng minh chi tiết tại [RUNTIME_PERFORMANCE_PROFILING.md](./RUNTIME_PERFORMANCE_PROFILING.md). Giảm xuống dưới ~25% mà vẫn giữ bước vật lý Gazebo 250 Hz đòi hỏi chuyển `amr_robot_agent` sang C++ `rclcpp` ở giai đoạn tương lai.
2. **FPS trình duyệt trong môi trường sandbox:** Live Map Canvas chạy nền 60 FPS trên trình duyệt desktop có hardware acceleration, trong khi trình duyệt headless sandbox không GPU của subagent đo `8–23 FPS` (WebSocket vẫn ổn định `9.8–9.9 Hz`).
3. **Phạm vi dự án:** Vẫn giữ nguyên 5 robot chuẩn + 1 robot debug trên `warehouse_large` (`36 m × 24 m`); không triển khai lại profile 10/20 robot; không triển khai phần cứng thật Phases 8–9; toàn bộ container `airport_guide_*` trên host hoàn toàn không bị tác động.

---

## 5. Lệnh Copy-Paste để Chạy lại Hệ thống

```bash
# 1. Khởi động 5 robot Gazebo GPU Headless trên warehouse_large (36m x 24m)
make demo-5-gpu

# 2. Hoặc chạy kèm giao diện 3D Gazebo GUI (NVIDIA RTX A3000)
make demo-5-gui

# 3. Mở Dashboard Industrial Light Theme tại:
#    http://127.0.0.1:15173

# 4. Chạy lại toàn bộ 34 unit tests (Python + TypeScript)
make test

# 5. Chạy lại benchmark CPU đối chứng trước/sau
python3 scripts/run_phase75_cpu_benchmark.py --label verify --out benchmarks/results/verify_cpu.json

# 6. Chạy lại bài nghiệm thu cuối 10 đơn hàng E2E Phase 7.5
python3 scripts/run_phase75_uat.py

# 7. Dừng sạch mô phỏng (không ảnh hưởng các dự án Docker khác)
make stop-sim
```
