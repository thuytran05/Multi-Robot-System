# Kiến trúc Hiển thị Dashboard Light Theme 60 FPS & Tuyến đường Toàn Hành trình (Phase 7.5)

Tài liệu này mô tả kiến trúc giao diện **Industrial Light Dashboard**, hệ thống **màu sắc chuẩn hóa theo loại trạm**, cơ chế **RMF Planned Route toàn giai đoạn nhiệm vụ (Full Mission-Leg Route)** kết hợp **chiếu đoạn polyline liên tục (`pathProjection.ts`)**, và thành phần **System Resources Trend Chart 1 Hz** tách biệt khỏi WebSocket telemetry 10 Hz.

---

## 1. Hệ thống Design Tokens — Industrial Light Theme (Phase 7.5)

Toàn bộ 9 trang Dashboard và **Live Map Canvas 2D** sử dụng bộ design tokens thống nhất tại [`frontend/src/index.css`](../frontend/src/index.css) và [`frontend/src/utils/themeTokens.ts`](../frontend/src/utils/themeTokens.ts):

| Token | Mã màu | Phạm vi áp dụng |
| --- | --- | --- |
| `--bg-app` | `#F1F5F9` | Nền ứng dụng, thanh sidebar & khung chính |
| `--bg-card` | `#FFFFFF` | Thẻ nội dung, bảng dữ liệu, sàn kho Live Map |
| `--text-main` | `#0F172A` | Tiêu đề, nhãn dữ liệu chính, chữ trên Canvas |
| `--text-secondary` | `#64748B` | Nhãn phụ, metadata, legend |
| `--border-default` | `#E2E8F0` | Viền thẻ, đường kẻ lưới tọa độ kho (`grid`) |
| `--primary` | `#2563EB` | Nút hành động chính, liên kết active, trạm `INBOUND` |
| `warehouse.rack` | `#CBD5E1` | Kệ hàng (storage racks) trên Live Map Canvas |
| `warehouse.boundary` | `#94A3B8` | Tường bao kho `warehouse_large` (`36 m × 24 m`) |

---

## 2. Chuẩn hóa Màu Trạm Kho & 6 Trạng thái Trạm Sạc

Xóa bỏ hoàn toàn sự nhầm lẫn cũ (`CHARGER AVAILABLE` từng dùng cùng màu xanh lá `#10b981` với `SORTING`):

| Loại trạm | Màu nhận dạng cố định | Biểu tượng / Quy ước hiển thị |
| --- | --- | --- |
| **INBOUND** *(lấy hàng)* | Xanh dương `#2563EB` | Nền `#DBEAFE`, viền `#2563EB` |
| **SORTING** *(giao hàng)* | Xanh lá `#16A34A` | Nền `#DCFCE7`, viền `#16A34A` |
| **CHARGER** *(trạm sạc)* | Cam vàng `#D97706` | **Luôn giữ bản sắc màu cam vàng + biểu tượng `⚡`**, tuyệt đối không đổi sang màu xanh lá của Sorting |
| **WAIT** *(ô chờ)* | Xám `#64748B` | Nền `#F1F5F9`, viền `#64748B` |

Phân biệt **6 trạng thái tài nguyên trạm sạc** (nhất quán giữa Live Map Canvas, Charging Management, tooltip & legend, không thay đổi logic `StationResourceManager`):
- **`AVAILABLE`**: nền cam vàng nhạt `#FEF3C7`, viền `#D97706`, biểu tượng `⚡`.
- **`RESERVED`**: nền `#FEF3C7`, viền xanh dương `#2563EB` + nhãn robot giữ chỗ.
- **`OCCUPIED`**: nền cam đậm `#FDE68A`, viền `#EA580C` (cam đậm).
- **`CHARGING`**: nền amber `#F59E0B` đậm, biểu tượng sạc `⚡` nổi bật.
- **`VACATING`**: nền `#CCFBF1`, viền teal `#0D9488`.
- **`BLOCKED`**: nền `#FEE2E2`, viền đỏ `#DC2626`.

---

## 3. Hai Lớp Đường đi Độc lập & RMF Planned Route Toàn Hành trình (Phase 7.5)

Live Map giữ nguyên thiết kế vận hành sạch của Phase 7.3 (không vẽ đồ thị nền, không narrow-aisle cam, không tuyến tuần tra đỏ, không waypoint dots, không Actual Trail) với đúng **2 lớp đường độc lập**:

| Lớp hiển thị | Nguồn dữ liệu thực | Kiểu nét | Mặc định | Hành vi & Target Marker |
| --- | --- | --- | --- | --- |
| **1. RMF Planned Route** | `mission_route` + `mission_route_source` + `mission_destination_xy` (`route_planner.py`) | **Nét đứt (`[9, 6]`)**, đầu tròn (`round`) | **ON** | **Luôn hiển thị toàn bộ phần đường còn lại tới đúng đích giai đoạn nhiệm vụ hiện tại** (`INBOUND_*` khi đi lấy hàng, `SORTING_*` khi đi giao hàng, `CHARGER_*` khi đi sạc, `WAIT_*` khi về ô chờ) — không gộp pickup+dropoff cùng lúc. Target marker đặt chính xác tại `mission_destination_xy`. |
| **2. Nav2 Navigation Path** | `/<ns>/plan` (`nav2_path`, `nav2_path_seq`) | **Nét liền**, đầu tròn (`round`) | **OFF** | Đường dẫn thực tế từ `nav2_navfn_planner` tới goal điều hướng hiện tại (`current_nav_goal_xy`), không giả lập hoặc ép thành full mission. |

### Cơ chế Tạo Tuyến Toàn Giai đoạn Trung thực (`route_planner.py`)
`build_mission_leg_route()` phân tách minh bạch 3 nguồn (hiển thị trực tiếp trên Hover Tooltip của robot):
1. **`rmf_itinerary`**: Khi itinerary đã xác nhận từ `/rmf_traffic/itinerary_set` đã đi tới tận `mission_destination_xy` (sai số `<= 0.45 m`).
2. **`rmf_itinerary_plus_graph`**: Khi RMF mới cấp itinerary từng phân đoạn ngắn -> giữ nguyên phần RMF itinerary đã lên lịch ở đầu, nối tiếp phần đuôi dự kiến bằng đường đi hợp lệ trên đồ thị điều hướng có hướng (directed nav-graph) tới `mission_destination` (tuyệt đối không nối thẳng xuyên tường/kệ hàng).
3. **`graph_preview`**: Khi nhiệm vụ vừa giao và Open-RMF chưa phát itinerary đầu tiên -> hiển thị tuyến dự kiến trên đồ thị tới đích giai đoạn.

---

## 4. Cắt Đường Liên tục 60 FPS (`pathProjection.ts`) & 5 Màu Robot Tương phản Cao

- **Thuật toán Chiếu Đoạn Polyline Đơn điệu (`frontend/src/utils/pathProjection.ts`):**
  - Mỗi khung hình `requestAnimationFrame` (mục tiêu **60 FPS**), tính pose nội suy `(rx, ry, yaw)` đúng **1 lần**, chiếu vuông góc lên từng đoạn thẳng polyline theo chiều dài cung tích lũy (`RouteProgressTracker`) và vẽ cả đường lẫn robot tại đúng pose đó -> **0 kéo ngược về phía sau robot**, tự reset tức thì khi đổi phiên bản đường (`mission_route_seq` / `nav2_path_seq`) hoặc chuyển chặng pickup -> dropoff.
  - Được bảo vệ bởi **`10 / 10` unit tests** (`frontend/src/utils/pathProjection.test.ts`), bao gồm kiểm chứng nối đuôi `mission_route` và chuyển đổi chặng `INBOUND -> SORTING`.
- **Bảng màu 20 robot tối ưu nền sáng (`frontend/src/utils/robotPalette.ts`):** Màu cố định theo `robot_id` (`robot_01..05` đậm, độ tương phản cao trên sàn trắng `#FFFFFF`), tách biệt hoàn toàn với huy hiệu trạng thái (`IDLE`, `NAVIGATING`, `CHARGING`, `SAFE_STOP`, `FAULT`).

---

## 5. System Resources Monitoring 1 Hz & Trend Chart (`SystemResourcesPanel.tsx`)

- **Backend (`backend/app/resource_monitor.py` + `GET /api/resources?window_min=5|15|30`):**
  - Thread nền độc lập **1 Hz** (tách khỏi WebSocket 10 Hz), lưu lịch sử bằng `deque(maxlen=1800)` (tối đa 30 phút, không phình RAM).
  - Đo và tách biệt rõ: **Host CPU/RAM**, **Docker Project CPU/RAM** (cgroup v2 của `warehouse_amr_ros` + `warehouse_amr_backend`), **NVIDIA GPU Util/VRAM** (`N/A` nếu không khả dụng), và **Gazebo RTF**.
- **Frontend (`frontend/src/components/SystemResourcesPanel.tsx`):**
  - Polling `/api/resources` mỗi **1 giây**, hỗ trợ chọn cửa sổ **`5m` / `15m` / `30m`**.
  - KPI pills hiển thị **10s Rolling Average** đi kèm **Raw Peak** (không che giấu spike).
  - Biểu đồ SVG trend thời gian thực với trục **Y cố định `0–100%`** cho CPU/GPU/RAM %, tích hợp trên cả trang **Overview** và **Analytics**.
