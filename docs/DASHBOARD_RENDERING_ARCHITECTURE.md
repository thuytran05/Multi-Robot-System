# Kiến trúc Hiển thị Dashboard 60 FPS & Trực quan hóa Quỹ đạo AMR

Tài liệu này mô tả kết quả audit đường ống hiển thị trước Phase 7.2, kiến trúc tối ưu đã triển khai trong `backend/` + `frontend/`, thiết kế phân biệt 3 lớp quỹ đạo, bảng màu định danh 20 robot và đánh giá Canvas 2D so với WebGL/PixiJS.

---

## 1. Kết quả Audit đường ống cũ (Trước Phase 7.2)

Đường ống trước đây:
`RobotAgent (5 Hz) -> FleetAdapter (4 Hz) -> FastAPI /ws (4 Hz) -> React setSnapshot (4 Hz) -> LiveMapCanvas useEffect redraw`

Các điểm nghẽn phát hiện được:
1. **Tốc độ render bị khóa cứng theo tốc độ WebSocket (4 Hz):** Không có vòng lặp `requestAnimationFrame` và không có nội suy pose/yaw -> robot nhảy từng bước 250 ms/lần nên nhìn giật rõ rệt.
2. **React re-render toàn cây DOM ở mỗi gói WebSocket:** Mỗi frame WebSocket gọi `setSnapshot` làm re-render cả sidebar, bảng nhiệm vụ và canvas, đồng thời vẽ lại toàn bộ lưới 1m, kệ hàng, trạm và đường lane từ đầu.
3. **Gói tin WebSocket dư thừa:** Gửi đủ 100 event logs và 120 mẫu `throughput_history` ở mọi tick.
4. **Hiển thị tuyến đường gây hiểu lầm:** Chỉ nối thẳng các waypoint trong `route_waypoints` (đồ thị thô) bằng màu trạng thái (`STATE_COLORS[rob.state]`), không tách biệt tuyến kế hoạch RMF, đường hoạch định Nav2 và quỹ đạo robot đã thực đi; các robot cùng trạng thái `NAVIGATING` bị tô chung một màu xanh lá và chồng tuyến lên nhau không phân biệt được.

---

## 2. Kiến trúc Hiển thị mới (Phase 7.2)

### 2.1. Tách tốc độ Telemetry khỏi tốc độ Render (10 Hz Stream + 60 FPS Canvas)
- **ROS 2 & Backend:**
  - `amr_robot_agent` phát `RobotTelemetry` ở **10 Hz** (chỉ đọc TF cục bộ, không tăng tần số LiDAR hay Nav2).
  - `amr_fleet_adapter` giữ vòng điều phối RMF ở **4 Hz**, phát `/fleet/state_json` ở **10 Hz** kèm trường thực `rmf_itinerary` (từ `/rmf_traffic/itinerary_set`), `nav2_path` (từ `/<ns>/plan`, đã downsample gọn <= 64 điểm), `target_xy`, và `pose_wall_ts`.
  - FastAPI `/ws` đẩy frame ở **10 Hz** (`0.10s`), cắt gọn inline `events` (40 bản ghi gần nhất; lịch sử đầy đủ vẫn qua REST `/api/logs`) và `throughput_history`.
- **Frontend (`frontend/src/hooks/useFleetStream.ts`):**
  - Lưu toàn bộ telemetry thời gian thực vào mutable ref (`telemetryRef.current`) với `prevPose` / `currPose` và `performance.now()`.
  - Throttle React state (`setSnapshot`) xuống **~3.5 Hz** (`280 ms`) cho bảng dữ liệu & KPI -> loại bỏ hiện tượng React DOM thrashing.
- **Dual-Layer Canvas 2D (`frontend/src/components/LiveMapCanvas.tsx`):**
  - **Static Offscreen Layer:** Pre-render sàn kho, lưới 1m/5m, thước tọa độ, các lane đồ thị RMF, kệ hàng, vật cản tĩnh và các trạm lên offscreen `<canvas>` (chỉ vẽ lại khi đổi layout hoặc zoom/pan).
  - **Dynamic Foreground Layer (60 FPS `requestAnimationFrame`):** Mỗi frame chỉ `ctx.drawImage(staticCanvas, 0, 0)` (< 0.1 ms), sau đó vẽ mutex động, quỹ đạo thực, tuyến kế hoạch RMF, đường Nav2 và robot với `devicePixelRatio` sắc nét.

### 2.2. Nội suy Pose & Angle Wrapping (`±π`) An toàn
- Nội suy tuyến tính giữa mẫu `prev` và `curr` trên khoảng lấy mẫu thực `dtMs` (kẹp trong `[60 ms, 350 ms]`), với hệ số `alpha = clamp(elapsed / dtMs, 0, 1.0)`:
  - **Không ngoại suy vô hạn (zero unbounded extrapolation):** Khi mất gói tin hoặc robot dừng, `alpha` kẹp tại `1.0` -> robot dừng chính xác tại tọa độ thật cuối cùng, tuyệt đối không trôi xuyên tường hay sai lệch vị trí.
  - **Angle wrapping đúng chuẩn `±π`:** Sử dụng `shortestAngleDelta(prevYaw, currYaw)` đưa sai lệch góc về `[-π, +π]` trước khi nội suy nên robot không bao giờ quay ngược 358° khi đi qua góc `±180°`.

---

## 3. Phân biệt 3 lớp Quỹ đạo & Đường đi

| Lớp hiển thị | Nguồn dữ liệu thực | Kiểu nét | Quy tắc đảm bảo chính xác |
|---|---|---|---|
| **1. RMF Planned Route** | `/rmf_traffic/itinerary_set` (`rmf_itinerary`, fallback `route_waypoints`) | **Nét đứt (`[9, 5]`)** + vòng tròn tâm mục tiêu | Cắt bỏ các điểm đã đi qua sau lưng robot; hỗ trợ offset trực quan nhỏ (`±2.2 px`) giữa các robot trên cùng hành lang nhưng vẫn neo đầu/cuối vào tọa độ thật. |
| **2. Nav2 Global Path** | `/<ns>/plan` (`nav2_path`, downsample <= 64 điểm) | **Nét chấm mảnh (`[2.5, 4.5]`)** | Chỉ hiển thị đường hoạch định tránh vật cản thật từ Nav2 `planner_server`, tự xóa khi robot IDLE/CHARGING. |
| **3. Actual Traveled Trajectory** | Ring buffer phía client từ chuỗi pose TF thật (tối đa **320 điểm/robot**, bước tối thiểu `0.08 m`) | **Nét liền đậm (`2.0–2.8 px`)** | **Luôn kết thúc tại đúng pose nội suy hiện tại của robot** (không có khe hở); tự reset nếu phát hiện bước nhảy teleport `> 2.5 m` hoặc khi nhấn **Clear Trails**. |

---

## 4. Bảng màu Định danh 20 Robot & Tương tác Bản đồ Thương mại

- **Tách biệt hoàn toàn Màu định danh và Trạng thái (`frontend/src/utils/robotPalette.ts`):**
  - 20 màu tương phản cao cố định theo `robot_id` (`robot_01..robot_20`), nhất quán 100% trên: **Live Map**, **Robot Legend**, **Selected Robot Inspector**, **Robot Management**, **Task Management**, **Charging Management**, và **Analytics**.
  - Trạng thái (`IDLE`, `NAVIGATING`, `PICKING_UP`, `DROPPING_OFF`, `CHARGING`, `WAITING_TRAFFIC`, `SAFE_STOP`, `FAULT`) được thể hiện riêng bằng **vòng viền trạng thái**, **icon micro-badge** (`▶`, `●`, `▲`, `▼`, `⚡`, `⏸`, `■`, `!`) và **state badge** màu riêng.
- **Tương tác xử lý trùng tuyến (Overlapping Routes):**
  - Click trực tiếp robot trên bản đồ hoặc chip trong **Robot Legend** để chọn -> **highlight tuyến & robot đang chọn, làm mờ các robot khác xuống 22–25% độ mờ**.
  - Hover hiển thị **tooltip** đầy đủ tọa độ `(x, y, yaw)`, vận tốc, pin, nhiệm vụ và đích đến.
  - Đầy đủ bộ công cụ: **RMF Planned**, **Nav2 Path**, **Actual Trails**, **Selected Only**, **Clear Trails**, **Zoom In/Out (+/−)**, **Scroll Zoom**, **Drag Pan**, và **Fit to Map**.

---

## 5. Kết quả Đo thực tế & Đánh giá Canvas 2D vs WebGL/PixiJS

- **Kết quả đo thực tế trên trình duyệt với 5 robot Gazebo chạy đồng thời:**
  - Tốc độ khung hình thực tế trong lúc robot di chuyển: **60 FPS** (đạt mục tiêu 60 FPS, vượt xa yêu cầu tối thiểu 30 FPS).
  - Tần số telemetry WebSocket thực đo: **9.6–9.9 Hz**.
  - 0 lỗi console, 0 lỗi trang, 0 yêu cầu HTTP thất bại.
- **Đánh giá có cần chuyển sang WebGL / PixiJS hay không:**
  - Với kiến trúc Dual-Layer Canvas 2D (offscreen static map cache + dynamic foreground layer), chi phí vẽ mỗi frame cho 5–20 robot và 320 điểm trail/robot chỉ dưới **1–2 ms** (dư tải cho 60 FPS = 16.6 ms/frame) và không cần thêm phụ thuộc nặng hay ngữ cảnh WebGL (tránh lỗi WebGL context loss trên máy headless/remote).
  - **Kết luận:** Giữ **Dual-Layer Canvas 2D** cho quy mô 1–20 robot; chỉ cần cân nhắc chuyển sang WebGL/PixiJS nếu mở rộng lên >100 robot kèm point-cloud LiDAR dày đặc theo thời gian thực.
