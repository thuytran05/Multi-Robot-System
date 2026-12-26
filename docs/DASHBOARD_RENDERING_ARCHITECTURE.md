# Kiến trúc Hiển thị Dashboard 60 FPS & Thuật toán Rút ngắn Tuyến đường Liên tục (Phase 7.3)

Tài liệu này mô tả kiến trúc hiển thị tối giản, chuyên nghiệp cho **Live Map** của `warehouse_amr_system` trên bản đồ kho chuẩn **`warehouse_large` (`36 m × 24 m`)**, đặc biệt là giải pháp **chiếu đoạn polyline theo chiều dài cung đơn điệu (Continuous Polyline Segment Projection)** giúp loại bỏ hoàn toàn hiện tượng đường đi tụt lại phía sau robot.

---

## 1. Thiết kế Giao diện Vận hành Sạch (Phase 7.3)

Live Map được thiết kế như giao diện vận hành AMR thương mại, không phải công cụ debug đồ thị:

- **Đã loại bỏ toàn bộ lớp vẽ gây nhiễu:**
  - Không vẽ đồ thị RMF navigation graph toàn kho lên sàn.
  - Không vẽ nét đứt cam của narrow aisle.
  - Không vẽ nét đứt đỏ tuyến tuần tra của vật cản động.
  - Không vẽ các chấm waypoint rải rác.
  - Không vẽ **Actual Trail** (đã gỡ bỏ ring buffer lưu trail trong `useFleetStream.ts`, nút `Actual Trails` và nút `Clear Trails`).
  - *(Toàn bộ dữ liệu Navigation Graph, narrow aisle mutex, dynamic obstacles trong Gazebo và logic tránh va chạm/điều phối Open-RMF/Nav2 vẫn được giữ nguyên 100% ở backend & ROS 2.)*
- **Chỉ giữ lại đúng 2 lớp đường điều phối & điều hướng độc lập:**

| Lớp hiển thị | Nguồn dữ liệu thực | Kiểu nét | Mặc định | Đặc điểm |
|---|---|---|---|---|
| **1. RMF Planned Route** | `/rmf_traffic/itinerary_set` (`rmf_itinerary`, kèm `rmf_itinerary_seq`) | **Nét đứt (`[9, 6]`)**, đầu tròn (`round`) + vòng tâm đích | **ON** | Tuyến điều phối không-thời gian của Open-RMF; chỉ vẽ phần đường còn lại phía trước robot. |
| **2. Nav2 Navigation Path** | `/<ns>/plan` (`nav2_path`, kèm `nav2_path_seq`) | **Nét liền**, đầu tròn (`round`) | **OFF** | Đường dẫn thực từ `nav2_navfn_planner` (tuyệt đối không giả lập bằng nối waypoint); chỉ vẽ phần đường còn lại phía trước robot. |

---

## 2. Giải quyết triệt để lỗi Đường đi tụt lại phía sau Robot (`pathProjection.ts`)

### 2.1. Nguyên nhân của thuật toán cũ (`trimRouteAhead`)
Thuật toán cũ tìm **đỉnh waypoint rời rạc gần nhất** (`pts[i]`). Trên hành lang dài có các waypoint cách nhau 5–14 m (ví dụ `(3.2, 2.7) -> (10.5, 2.7)`), khi robot đi đến `x = 6.0 m`, đỉnh gần nhất vẫn là `(3.2, 2.7)` phía sau lưng -> giao diện kéo ngược một đoạn thẳng về phía sau robot cho tới khi robot vượt qua trung điểm mới nhảy đột ngột sang đỉnh kế tiếp.

### 2.2. Thuật toán mới (`frontend/src/utils/pathProjection.ts`)
1. **Chiếu vuông góc lên từng đoạn thẳng (`projectPointOntoSegment`):** Tính hình chiếu chính xác $P = A + t(B - A)$ với $t \in [0, 1]$ trên từng đoạn $[A, B]$ và tọa độ chiều dài cung tích lũy $s = L_{\text{cum}}[i] + t \cdot \|B - A\|$.
2. **Định danh phiên bản đường dẫn (`computePathFingerprint`):** Kết hợp `task_id`, `rmf_itinerary_seq` / `nav2_path_seq`, số điểm và tọa độ đầu-giữa-cuối để phát hiện tức thì khi Open-RMF replan, Nav2 phát `/plan` mới, hoặc robot chuyển nhiệm vụ.
3. **Tiến độ đơn điệu theo chiều dài cung (`RouteProgressTracker`):**
   - Trên **cùng phiên bản đường dẫn**: tìm hình chiếu trong cửa sổ cục bộ quanh `prevArcS` (`[prevArcS - 0.35 m, prevArcS + 4.5 m]`) và chỉ tiến đơn điệu (`chosenArcS = max(prevArcS, localBest.arcS)`). Loại bỏ 100% hiện tượng kéo ngược tại waypoint thưa, góc cua 90° hay giao lộ tự cắt.
   - Khi **robot thực sự lùi / recovery** (`dist > 0.75 m` so với tiến độ đơn điệu và tìm thấy đoạn khác gần hơn rõ rệt): tự động đồng bộ lại tiến độ một cách có kiểm soát.
   - Khi **đổi sang phiên bản path mới**: reset tiến độ theo hình chiếu toàn cục (ưu tiên nhánh sớm nhất trên đường tự cắt).
4. **Bảo vệ sai lệch (Deviation Guard):** Nếu robot lệch khỏi đường dẫn quá `1.8 m` (stale route), ẩn đoạn đường thay vì vẽ đường nối giả xuyên qua kệ hàng hoặc tường. Chỉ neo trực tiếp đầu đường vào tâm robot khi khoảng cách chiếu `<= 0.45 m`. Khi robot hoàn thành nhiệm vụ / chuyển `IDLE` / còn dưới `0.12 m`, xóa đường ngay lập tức.
5. **Đồng bộ theo từng frame `requestAnimationFrame` (60 FPS):** Trong mỗi khung hình, tính pose nội suy `(rx, ry, yaw)` đúng **1 lần**, dùng chính `(rx, ry)` đó để cắt phần remaining path của cả RMF và Nav2, rồi vẽ đường và vẽ robot tại đúng `(rx, ry, yaw)` trên cùng hệ tọa độ.

### 2.3. Kiểm thử Unit Test (`frontend/src/utils/pathProjection.test.ts`)
Toàn bộ **8/8 unit tests** (chạy qua `make test`) đã PASS cho mọi trường hợp biên:
1. Chiếu chính xác trên hành lang thưa không snap về đỉnh.
2. Hành lang thẳng dài với waypoint thưa (7–14 m) rút ngắn đơn điệu, 0 kéo ngược.
3. Chuyển tiếp góc cua 90° mượt, không để sót đỉnh góc phía sau.
4. Đường tự giao chọn đúng nhánh đi đầu tiên, không nhảy tắt sang nhánh quay về.
5. Phiên bản path mới (replan / nhiệm vụ mới) reset tiến độ tức thì.
6. Bảo vệ lệch đường >1.8 m không vẽ cầu nối xuyên kệ hàng.
7. Chống rung nhiễu định vị 0.15 m nhưng vẫn cho phép rollback khi robot thực sự lùi recovery >0.75 m.
8. Tự xóa đường khi robot đến đích (`< 0.12 m`).

---

## 3. Pipeline 10 Hz -> 60 FPS & Chẩn đoán Trạng thái Robot

- **Telemetry 10 Hz + Dual-Layer Canvas 2D:** `amr_robot_agent` (10 Hz) → `amr_fleet_adapter` (10 Hz snapshot + `rmf_itinerary_seq` + `nav2_path_seq` + `idle_reason`) → FastAPI `/ws` (10 Hz) → `useFleetStream` (mutable `telemetryRef`, throttle React UI ~3.5 Hz) → Static Offscreen Canvas + 60 FPS `requestAnimationFrame` với nội suy góc `±π` không ngoại suy vô hạn.
- **Chẩn đoán trạng thái (`idle_reason`):** Hiển thị trực tiếp nguyên nhân thực tế (`WAITING_RMF_ASSIGNMENT`, `PICKUP_STATION_OCCUPIED`, `DROPOFF_STATION_OCCUPIED`, `RMF_NEGOTIATION`, `MOVING_TO_WAITING_BAY`, `LOW_BATTERY`, `CHARGING`, `ROBOT_UNAVAILABLE`, `NO_ELIGIBLE_TASK`, `DISPATCH_TIMEOUT`, `NAVIGATION_BLOCKED`, hoặc `UNKNOWN` kèm log chẩn đoán) trên Hover Tooltip, Selected Robot Inspector và bảng Robot Management.
- **Canvas 2D vs WebGL:** Với 5 robot trên kho `36 m × 24 m` và 2 lớp đường sạch, chi phí vẽ Canvas 2D chỉ < 1–2 ms/frame (đạt ổn định **60 FPS**), không cần chuyển sang WebGL/Three.js.
