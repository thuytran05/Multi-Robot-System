# Báo cáo Kiểm thử Nghiệm thu Người dùng (UAT) — Phase 7.2

Tài liệu ghi nhận kết quả kiểm thử đầu-cuối (End-to-End UAT) trên hệ thống thật **5 robot Gazebo Harmonic + Nav2 + AMCL + EKF + Native Open-RMF + FastAPI + React Dashboard** sau khi hoàn thành toàn bộ bản vá Phase 7.2 và tối ưu GPU NVIDIA.

---

## 1. Bảng Tổng hợp Kết quả Nghiệm thu

| Hạng mục UAT | Kịch bản thực thi thực tế | Chỉ tiêu nghiệm thu | Kết quả đo thực tế | Trạng thái |
|---|---|---|---|---|
| **UAT-1: Automated Unit & Hardening** | `make test` (`pytest -v tests/`) | 100% PASS (bao gồm OBB SAT, SDF GUI camera, API/WS, warehouse consistency) | **14 / 14 PASSED** trong 1.04s | **PASS** |
| **UAT-2: Continuous Multi-Task (5 robots, 20 burst tasks)** | `scripts/run_p72_soak_and_burst.py` Phase A (Wave 1: 12 đơn gồm trùng `INBOUND_1` & `SORTING_A`, Wave 2: 8 đơn đến giữa lúc đang giao) | Hoàn thành >= 20 đơn liên tiếp, 0 đơn fail, robot giao xong nhận tiếp không kẹt ở `SORTING_*` | Hoàn thành **20/20 đơn burst** (tại `t=1020.1s`), tiếp tục chạy lên **36/36 đơn** trong 30 phút, **0 fail**, 0 robot kẹt tại `SORTING_*` | **PASS** |
| **UAT-3: Post-Delivery Waiting Bay Vacate** | Quan sát robot khi không có đơn mới / đang chờ giải phóng trạm | Robot tự di chuyển hợp lệ qua Open-RMF `compose` về `WAIT_*` và chuyển `IDLE` | Xác nhận trên **4 robot (`robot_02..05`)** tự rời `SORTING_*` về `WAIT_*` qua `vacate_bay` Open-RMF, 0 lỗi `code: 4` | **PASS** |
| **UAT-4: Charging Commission Exclusion** | Hạ pin `robot_05` về 21% trong lúc đội xe đang xử lý hàng chờ | `robot_05` đi sạc, tắt `accept_dispatched_tasks` trong RMF, không tranh bid của các robot khác | `robot_05` về `CHARGER_4`, sạc liên tục, 0 đơn bị giao nhầm vào `robot_05`, 4 robot còn lại hoàn thành 36 đơn (`robot_01:13, robot_02:6, robot_03:12, robot_04:5`) | **PASS** *(lưu ý sạc 1× cần >30p để đầy 95%)* |
| **UAT-5: 30-Minute Continuous Soak + Burst** | 30 phút liên tục trên 5 robot GPU Gazebo (`benchmarks/results/phase72_soak_30min.json`) | RTF ổn định, RAM không rò rỉ, 0 va chạm (center & OBB), 0 deadlock, 0 livelock | **30.0 phút** (`1800.9s` wall / `1800.8s` sim), **RTF = 1.000**, **36 đơn hoàn thành**, **0 va chạm Center**, **0 va chạm OBB**, **0 deadlock/no-progress/livelock**, RAM `+0.49 GB` ổn định (`6.39 -> 6.88 GB`), VRAM phẳng `104 MiB`, CPU avg `43.2%`, GPU avg `3.6%`, availability `100%` | **PASS** *(3 cảnh báo IDLE tại `WAIT_*` đều là IDLE hợp lệ do 3 trạm `INBOUND` đã đủ 3 robot)* |
| **UAT-6: Gazebo 3D GUI (Fix Black Screen)** | `make demo-5-gui` trên ThinkPad P15 Gen 2 | Nhìn thấy kho 3D, kệ, trạm, robot di chuyển, không màn hình đen, dùng NVIDIA GPU | `glxinfo`: NVIDIA RTX A3000 OpenGL 4.6; `nvidia-smi`: `gz sim server` 79 MiB + `gz sim gui` 300 MiB (GPU 30%); ảnh chụp thực tế `benchmarks/results/gazebo_gui_5robots_live.png` xác nhận rõ kho 3D và robot di chuyển ở 100% RTF | **PASS** |
| **UAT-7: NVIDIA GPU Offloading Benchmark** | `scripts/run_gpu_benchmark.py` (CPU vs GPU, seed=42, 1/5/10/20 Gazebo robots) | Giảm CPU, giữ đúng LaserScan & an toàn, đo thực tế | 1 robot: `-32.7%` CPU avg; 5 robots: `-13.9%` CPU peak, RTF 0.999; **10 robots: GPU mở khóa chạy thành công RTF = 0.848 (35.6s boot, 0 va chạm)** khi CPU-only failed boot; 20 robots Gazebo chạm trần CPU 8 nhân | **PASS** *(1–10 Gazebo; 20 robot dùng lightweight)* |
| **UAT-8: Dashboard 60 FPS, Paths, Colors & Interaction** | Mở `http://127.0.0.1:15173` trực tiếp trên trình duyệt khi 5 robot Gazebo chạy | >= 30 FPS (mục tiêu 60 FPS), 5 màu cố định đồng nhất, 3 lớp quỹ đạo tách biệt, tương tác đầy đủ, 0 lỗi console | Đo thực tế **60 FPS** · **9.8 Hz WS**, 5 màu riêng nhất quán trên Live Map/Robots/Tasks/Analytics, đầy đủ RMF Planned / Nav2 Path / Actual Trail, highlight/dim, Selected Only, Clear Trails, Zoom/Fit, **0 lỗi console/HTTP** | **PASS** |

---

## 2. Phân tích Chi tiết Hành vi IDLE trong Soak Test 30 Phút (Mục 3.4)

Trong toàn bộ 30 phút (1800.9 giây) chạy liên tục 5 robot Gazebo:
- **Số lần hoàn thành đơn theo từng robot:**
  - `robot_01`: **13 đơn**
  - `robot_02`: **6 đơn**
  - `robot_03`: **12 đơn**
  - `robot_04`: **5 đơn**
  - `robot_05`: **0 đơn** (được hạ pin xuống 21% từ phút thứ 3.7 để kiểm chứng sạc -> docked sạch tại `CHARGER_4`)
  - **Tổng cộng:** **36 đơn hoàn thành**, **0 đơn lỗi**, **0 đơn hủy**, tỉ lệ thành công **100.0%**.
- **Phân biệt IDLE hợp lệ vs IDLE bất thường:**
  - **IDLE bất thường tại trạm giao hàng (`SORTING_*`):** **0 lần** (đã khắc phục triệt để lỗi P0!).
  - 3 cảnh báo từ bộ đếm tự động trong `phase72_soak_30min.json` (tại `t=47s` với `robot_04/05` ở `WAIT_4/WAIT_5` và `t=1730s` với `robot_02` ở `WAIT_5`) đều là **IDLE hợp lệ tại ô chờ `WAIT_*`** khi toàn bộ 3 trạm `INBOUND_1..3` hoặc 4 trạm `SORTING_A..D` đã có robot/tác vụ đang chiếm quyền capacity=1. Ngay khi trạm giải phóng, robot rời `WAIT_*` nhận đơn mới bình thường.
- **Minh chứng Native Open-RMF xuyên suốt 30 phút:**
  - `easy_full_control_active`: `true`
  - `participants_count`: `5`
  - `itinerary_updates`: **413**
  - `negotiations_triggered / concluded`: **8 / 8** (100% hòa giải thành công)
  - `bids_received / tasks_dispatched`: **39 / 39**
