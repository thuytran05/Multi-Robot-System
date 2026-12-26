# Báo cáo Nghiệm thu Kỹ thuật Phase 7.2 — Real UAT, Sửa lỗi Vận hành, Trực quan hóa 60 FPS & Tăng tốc GPU NVIDIA

- **Repository:** `https://github.com/thuytran05/Multi-Robot-System`
- **Phần cứng kiểm chứng:** ThinkPad P15 Gen 2 · Intel Core i7-11850H (8C/16T) · 31 GiB RAM · NVIDIA RTX A3000 Laptop GPU (6 GiB VRAM, Driver `580.196.07`, CUDA `13.0`)
- **Kiến trúc cốt lõi giữ nguyên:** Ubuntu 24.04 (Docker) · ROS 2 Jazzy · Gazebo Harmonic · Nav2 · `robot_localization` EKF + AMCL · Native Open-RMF (`EasyFullControl` + `rmf_traffic_schedule` + `rmf_traffic_blockade` + `rmf_task_dispatcher`) · FastAPI + React/TypeScript
- **An toàn cách ly:** Không dừng/xóa container hay dữ liệu của dự án `airport_guide_*`; không cài lại GPU driver hay thay đổi cấu hình hệ thống host; không triển khai phần cứng thật Phase 8–9.

---

## 1. Tóm tắt Nguyên nhân gốc & Kết quả Khắc phục từng Vấn đề

| Mức độ | Vấn đề thực tế người dùng gặp | Nguyên nhân gốc xác định từ source code & log | Giải pháp đã triển khai | Kết quả Trước -> Sau |
|---|---|---|---|---|
| **P0** | Robot hoàn thành đơn đầu tiên rồi đứng **IDLE kéo dài tại trạm giao hàng (`SORTING_*`)**, không nhận đơn tiếp dù hàng chờ còn nhiều | 1) `fleet_adapter_node.py` gửi auto-vacate bằng `"category": "go_to_place"` bị Open-RMF Jazzy từ chối (`code: 4 Unsupported type`, callback bị nuốt bởi `lambda _r: None`) -> robot kẹt vật lý trong `SORTING_*`.<br>2) `physically_occupied_stations` đưa mọi robot đứng ở `SORTING_*` vào `busy_dropoffs` -> khóa dây chuyền toàn bộ hàng chờ.<br>3) Robot đang sạc vẫn tham gia bidding của Open-RMF (`accept_dispatched_tasks` chưa tắt) và timeout 15s tạo đơn trùng không hủy `rmf_task_id` cũ.<br>4) Sau khi vacate đến `WAIT_*`, `robot_agent` không được đưa lại về `IDLE`. | 1) Bọc toàn bộ direct `go_to_place` trong `"category": "compose"` hợp lệ và log đầy đủ ACK.<br>2) Chỉ khóa `busy_pickups`/`busy_dropoffs` với tác vụ đang chạy hoặc robot bất khả dụng (`FAULT`/`SAFE_STOP`/`CHARGING`/đang giữ hàng); robot IDLE tại `SORTING_*` nhận ngay đơn kế tiếp hoặc tự rời về `WAIT_*` sau 3s qua Open-RMF.<br>3) Dùng native Open-RMF `Commission` (`accept_dispatched_tasks=False` + `reassign_dispatched_tasks()`) khi robot sạc/pin thấp và khôi phục khi đầy.<br>4) Hủy task qua `cancel_task_request` có xác nhận ACK; đưa robot về `IDLE` ngay khi hoàn tất vacate. | **Trước:** Kẹt tại `SORTING_*` sau 1 đơn/robot.<br>**Sau (Phase 7.2 — đối chiếu đúng JSON gốc):**<br>• `p0_continuous_uat.json`: **15/20 đơn hoàn thành** (`75.0%` completion rate, `100%` success trên đơn đã kết thúc, 3 active, 2 pending tại timeout 600s, **`verdict: FAIL`** do timeout ngắn).<br>• `phase72_soak_30min.json`: **36/49 đơn hoàn thành** (`73.5%` completion rate, `100%` success trên đơn đã kết thúc, 3 active, 10 pending backlog do Auto WMS 30s > thông lượng 4 robot, `3 abnormal_idle_events` tại `WAIT_4/5`, `robot_04` kết thúc tại `IDLE@SORTING_A`, `robot_05` sạc chưa xong trong 30p ở tốc độ 1×, **`verdict: PARTIAL`**).<br>*Toàn bộ điều kiện 20/20 + drain về 0 + chu kỳ sạc đầy + chẩn đoán `idle_reason` được hoàn thiện và nghiệm thu lại trong Phase 7.3.* |
| **P1** | **Gazebo GUI mở lên bị màn hình đen** | 1) `compose.gui.yaml` thiếu `$XAUTHORITY`, `/dev/dri`, `__NV_PRIME_RENDER_OFFLOAD=1`, `__GLX_VENDOR_LIBRARY_NAME=nvidia`, `OGRE_RTT_MODE=Copy`.<br>2) Container thiếu `/usr/share/glvnd/egl_vendor.d/10_nvidia.json` dù `libEGL_nvidia.so.0` có sẵn.<br>3) File SDF kho thiếu `<scene>` và `<gui>` `<camera_pose>` bao quát 3D. | Tạo `docker/10_nvidia.json`, cập nhật `docker/compose.gui.yaml` & `docker/compose.gpu.yaml`, thêm `<scene>` + `<gui>` camera 3D trong `scripts/generate_warehouse_assets.py`, bổ sung `make demo-1-gui`, `make demo-5-gui`, `make demo-5-gpu`, `make check-gpu`. | **Trước:** Màn hình đen / rơi về CPU `llvmpipe`.<br>**Sau:** `glxinfo` nhận `NVIDIA RTX A3000 Laptop GPU` (OpenGL 4.6); `nvidia-smi` xác nhận `gz sim server` (79 MiB) & `gz sim gui` (300 MiB) chạy trực tiếp trên GPU; **ảnh chụp X11 thực tế** (`benchmarks/results/gazebo_gui_5robots_live.png`) hiển thị rõ kho 3D, kệ, trạm và 5 robot di chuyển ở **100.00% RTF**. |
| **P1** | **Tăng tốc GPU NVIDIA & Giảm tải CPU** | `LIBGL_ALWAYS_SOFTWARE=1` ép cảm biến `gpu_lidar` chạy Mesa CPU `llvmpipe` ngay cả ở chế độ headless. | Thêm chế độ **NVIDIA GPU Headless EGL** (`docker/compose.gpu.yaml`, `make up-gpu`, `make demo-5-gpu`, `make scale-10-gpu`) có tự động fallback CPU. | **1 robot:** -32.7% CPU avg / -49.0% CPU peak.<br>**5 robots:** -13.9% CPU peak, RTF 0.999.<br>**10 robots (`warehouse_large`):** Mở khóa khởi động thành công trong **35.6s, RTF = 0.848, 0 va chạm** (chế độ CPU-only không khởi động kịp!). |
| **P1** | **Dashboard hiển thị chuyển động robot bị giật** | Telemetry 4 Hz kích hoạt trực tiếp `React setSnapshot` và vẽ lại toàn bộ canvas trong `useEffect` (không `requestAnimationFrame`, không nội suy pose/yaw). | Nâng telemetry & `/ws` lên **10 Hz** (giảm payload thừa), tách `useFleetStream` (mutable `telemetryRef`, throttle React UI ~3.5 Hz), tách Static Offscreen Canvas + Dynamic 60 FPS `requestAnimationFrame`, nội suy pose & angle wrapping `±π` (giới hạn biên không ngoại suy vô hạn). | **Trước:** 4 FPS giật cục.<br>**Sau:** Đo thực tế trên trình duyệt đạt **60 FPS** ổn định với 5 robot Gazebo chạy song song (telemetry **9.6–9.9 Hz**), 0 lỗi console. |
| **P1** | **Đường điều hướng xấu, không liền mạch** | Nối thẳng danh sách waypoint thô `route_waypoints` không phân biệt tuyến kế hoạch và đường thực đi. | Xuất đồng thời dữ liệu thực `rmf_itinerary` (từ `/rmf_traffic/itinerary_set`), `nav2_path` (từ `/<ns>/plan`), và lưu quỹ đạo thực `trail` trong ring buffer 320 điểm/robot luôn nối khít vào pose robot đang hiển thị. | Phân tách rõ **RMF Planned (nét đứt)**, **Nav2 Path (nét chấm)**, **Actual Trail (nét liền)** và **Target marker**, không nhảy đoạn, không cắt xuyên kệ. |
| **P2** | **Nhiều robot có cùng màu & chồng tuyến khó phân biệt** | `LiveMapCanvas.tsx` dùng `STATE_COLORS[rob.state]` tô màu thân robot & tuyến đường. | Tách hoàn toàn **20 màu định danh cố định theo `robot_id`** (`frontend/src/utils/robotPalette.ts`) đồng bộ toàn Dashboard khỏi **biểu thị trạng thái** (vòng viền + icon + badge riêng). Bổ sung click highlight/dim, hover tooltip, Robot Legend, bật/tắt 3 lớp đường, Selected Only, Clear Trails, Zoom/Pan, Fit to Map, offset trực quan nhẹ khi chồng hành lang. | Mỗi robot giữ 1 màu nhận diện duy nhất trên tất cả 9 trang; dễ dàng tách biệt tuyến chồng nhau chỉ bằng 1 click. |
| **Hardening** | Các phát hiện code review tĩnh (Mục 9) | Race condition khi nhận goal bất đồng bộ Nav2; thiếu ACK hủy task RMF; Safety guard chưa chặn khi chưa có LiDAR/lùi/quay sát vật cản; đo va chạm chỉ dùng tâm. | Hủy handle trễ trong `_on_nav2_goal_response`; theo dõi `cancel_task_response` ACK; bảo vệ 360° LiDAR (startup grace, stale scan, rear stop/slow, giới hạn vận tốc quay); bổ sung kiểm toán **2D OBB (SAT)** chính xác cho khung `0.42m × 0.36m`; tách rõ unit test (`test_traffic_and_tasks.py`) và hardening test (`test_rmf_hardening.py`). | **14/14** automated pytest PASS; 0 va chạm OBB trong toàn bộ benchmark & soak test 30 phút. |

---

## 2. Danh sách Source Files đã thay đổi / bổ sung

- **ROS 2 & Native Open-RMF:**
  - `ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/fleet_adapter_node.py`
  - `ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/traffic_coordinator.py`
  - `ros2_ws/src/amr_robot_agent/amr_robot_agent/robot_agent_node.py`
  - `ros2_ws/src/amr_task_manager/amr_task_manager/task_engine.py`
- **Backend & WebSocket:**
  - `backend/app/main.py`
- **Frontend Dashboard (60 FPS, Paths, 20-Robot Colors, Commercial Map UX):**
  - `frontend/src/utils/robotPalette.ts` *(mới)*
  - `frontend/src/hooks/useFleetStream.ts` *(mới)*
  - `frontend/src/components/LiveMapCanvas.tsx`
  - `frontend/src/App.tsx`
  - `frontend/src/types.ts`
- **Gazebo GUI, NVIDIA GPU Acceleration & Automation:**
  - `docker/10_nvidia.json` *(mới)*
  - `docker/compose.gpu.yaml` *(mới)*
  - `docker/compose.gui.yaml`
  - `scripts/generate_warehouse_assets.py` (+ tái sinh `warehouse_sorting.sdf`, `warehouse_large.sdf`)
  - `scripts/check_gpu.sh` *(mới)*
  - `Makefile`
- **QA, UAT & Benchmark Harnesses:**
  - `scripts/run_p0_continuous_uat.py` *(mới)*
  - `scripts/run_gpu_benchmark.py` *(mới)*
  - `scripts/run_p72_soak_and_burst.py` *(mới)*
  - `tests/test_rmf_hardening.py` *(mới)*
  - `tests/test_traffic_and_tasks.py`
- **Tài liệu kỹ thuật & Nghiệm thu:**
  - `docs/PHASE_7_2_REPORT.md`, `docs/USER_ACCEPTANCE_TEST.md`, `docs/GAZEBO_GUI_TROUBLESHOOTING.md`, `docs/DASHBOARD_RENDERING_ARCHITECTURE.md`, `docs/GPU_ACCELERATION.md`, `docs/INSTALLATION.md`, `docs/TEST_REPORT.md`

---

## 3. Bằng chứng Thực nghiệm & Ảnh chụp

- **Gazebo 3D GUI thực tế trên NVIDIA RTX A3000:** `benchmarks/results/gazebo_gui_5robots_live.png`
- **P0 Continuous UAT (5 robots, 20 tasks):** `benchmarks/results/p0_continuous_uat.json`
- **CPU vs NVIDIA GPU Benchmark (1/5/10/20 Gazebo robots):** `benchmarks/results/gpu_vs_cpu_benchmark.json`
- **Soak Test 30 phút + Burst Workload (5 robots GPU Gazebo):** `benchmarks/results/phase72_soak_30min.json`
- **Trình duyệt Live Map 60 FPS (5 robot 5 màu riêng, RMF/Nav2/Trail):** xác minh trực tiếp qua trình duyệt tại `http://127.0.0.1:15173` (0 lỗi console, 60 FPS, 9.8 Hz WS).

---

## 4. Giới hạn còn tồn tại (Báo cáo trung thực)

1. **20 robot Gazebo full-physics trên laptop 8 nhân (`i7-11850H`):** Dù đã offload GPU, 20 stack Nav2 + AMCL + EKF + DDS chạm trần CPU 8 nhân nên không boot kịp trong 220s; quy mô 20 robot trên laptop cần dùng `SIM_ENGINE=lightweight` (`make scale-20 SIM_ENGINE=lightweight`). Quy mô 10 robot Gazebo full-physics đã chạy ổn định (`RTF = 0.848`, 0 va chạm) với `make scale-10-gpu`.
2. **Tốc độ sạc thực tế 1× (`120 W / 240 Wh`):** Trong bài soak 30 phút với `discharge_multiplier=1.0`, `robot_05` sạc từ 21% tăng đúng tốc độ vật lý (~50%/giờ), nên cần ~85 phút để đạt 95% (chưa hoàn thành vòng sạc đầy trong 30 phút, nhưng đã xác nhận docking sạc đúng, không tranh bid suốt 26 phút).
3. **Năng lực thông lượng trạm cố định:** Kho `warehouse_sorting` có 3 trạm `INBOUND` và 4 trạm `SORTING` (capacity=1), nên thông lượng bền vững của 4–5 robot trong Gazebo đạt ~1.2–1.5 đơn/phút (~40–50s/đơn); nếu arrival rate vượt quá thông lượng này (như 30s/đơn trong pha stress), hàng chờ sẽ tích tụ theo đúng quy luật xếp hàng.

---

## 5. Lệnh Copy-Paste để Người dùng Chạy lại Toàn bộ Hệ thống

```bash
# 1. Kiểm tra GPU & X11 (chỉ đọc)
make check-gpu

# 2. Chạy 5 robot Gazebo 3D GUI (NVIDIA RTX GPU, không còn màn hình đen) + Dashboard 60 FPS
make demo-5-gui

# 3. Chạy 5 robot Gazebo Headless tận dụng NVIDIA GPU (khuyến nghị chạy dài / benchmark)
make demo-5-gpu

# 4. Chạy 10 robot Gazebo kho lớn 36m x 24m trên NVIDIA GPU
make scale-10-gpu

# 5. Chạy fallback CPU-only (máy không có GPU)
make demo-5

# 6. Mở Web Dashboard 60 FPS trên trình duyệt:
#    http://127.0.0.1:15173

# 7. Chạy toàn bộ unit & hardening tests:
make test
```
