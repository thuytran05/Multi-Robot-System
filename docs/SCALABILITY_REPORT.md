# Báo cáo Mở rộng Quy mô Kho & Đội xe (Scalability Report) — `warehouse_amr_system`

## 1. Phân tích Giới hạn Hình học của Kho Mặc định (`20 m × 15 m`)

Kho mặc định `config/warehouse/warehouse_layout.yaml` (`20.0 m × 15.0 m`, 3 Inbound, 4 Sorting, 4 Charger, 5 Waiting, 27 nút hành lang, diện tích di chuyển khả dụng ~`200 m²`) được giữ nguyên làm **kịch bản tiêu chuẩn cho 1–5 robot** (`dev_1`, `standard_5`).

Khi ép 10–20 robot vào kho `20 m × 15 m`:
- **Tỷ lệ chiếm dụng nút đồ thị (Graph Node Occupancy):** 20 robot / 27 nút hành lang = **74%** -> 11 robot phải spawn trực tiếp trên các nút trục chính (`I_SW`, `I_NW`, `I_SE`, `I_NE`, hành lang giữa).
- **Mật độ mặt sàn:** `~10 m²/robot` ở 20 robot (giảm 4× so với `40 m²/robot` ở 5 robot).
- **Kết quả thực nghiệm kiểm toán (Commit `ed1b444`, fair benchmark `180 s`):**
  - `scale_10` (`20×15m`, lightweight): xảy ra `1` va chạm ground-truth (`min dist = 0.006 m`).
  - `stress_20` (`20×15m`, lightweight): tắc cứng (`0` đơn xong, `37.0 m` di chuyển, `6` va chạm ground-truth, `6/6` thương lượng RMF không kết luận được).

---

## 2. Thiết kế Kỹ thuật Kho Quy mô lớn `warehouse_large` (`36.0 m × 24.0 m`)

Kho lớn `config/warehouse/warehouse_large_layout.yaml` **không phóng to tùy ý**, mà được tính toán trực tiếp từ hình học robot, bán kính quay, sức chứa hành lang, số trạm chức năng và mật độ giao thông mục tiêu cho **10–20 robot**:

### 2.1. Tham số đầu vào từ Robot Profile (`diff_drive_profile.yaml`)
- **Footprint khung robot:** $L = 0.42\text{ m}$, $W = 0.36\text{ m}$ -> bán kính ngoại tiếp $R_c = \frac{1}{2}\sqrt{0.42^2 + 0.36^2} = 0.277\text{ m}$ (đường kính xoay $D_c = 0.553\text{ m}$).
- **Nav2 local/global inflation:** `footprint = 0.44 m × 0.38 m` + `inflation_radius = 0.38 m` -> bề rộng hiệu dụng có vùng đệm an toàn $\approx 1.14\text{ m}$.
- **Open-RMF profile:** `footprint = 0.28 m`, `vicinity = 0.42 m`; khoảng cách giãn cách tối thiểu giữa các nút kế tiếp $\ge 2.0\text{ m}$.

### 2.2. Tính toán Bề rộng Hành lang & Sức chứa Trạm

| Yếu tố thiết kế | Kho mặc định (`warehouse_sorting`) | Kho lớn (`warehouse_large`) | Cơ sở tính toán kỹ thuật |
| --- | --- | --- | --- |
| Kích thước tổng | `20.0 m × 15.0 m` (`300 m²`) | **`36.0 m × 24.0 m` (`864 m²`)** | Diện tích mặt sàn trống `~668 m²` -> `33.4 m²/robot` ở 20 robot (tương đương `40 m²/robot` của 5 robot ở kho nhỏ) |
| Số khối giá kệ (Racks) | `6` giá kệ (2 hàng × 3 cột) | **`12` giá kệ** (3 hàng × 4 cột) | Tách 2 trục ngang express & 3 hành lang dọc |
| Trục chính một chiều vòng ngoài | `2.2–2.4 m` (1 trục ngang giữa) | **`2.60 m`** + **2 trục ngang Express** (`y=9.0m`, `y=15.0m`) | $W_{\text{1-way}} = 2.60\text{ m} > 2 \times 0.66 + 1.28\text{ m}$ dự phòng né vật cản động |
| Hành lang dọc rộng (2 chiều) | `1` hành lang (`2.00 m`) | **`2` hành lang** (`x=18.0m`, `x=25.5m`, **`2.60 m`**) | $2.60\text{ m} \ge 2 \times D_c (1.11\text{ m}) + 1.49\text{ m}$ khoảng hở tránh nhau an toàn |
| Hành lang hẹp có Mutex RMF | `1` hành lang (`1.30 m`, 2 mutex) | **`1` hành lang** (`x=10.5m`, `1.40 m`, 3 mutex `large_narrow_{s,m,n}`) | Đảm bảo kiểm chứng `mutex_group_supervisor` ở quy mô 10–20 robot |
| Trạm Inbound (`capacity=1`) | `3` (`INBOUND_1..3`) | **`6`** (`INBOUND_1..6`, giãn cách `3.0 m`) | Cho phép 6 robot lấy hàng song song |
| Trạm Sorting (`capacity=1`) | `4` (`SORTING_A..D`) | **`8`** (`SORTING_A..H`, giãn cách `2.4 m`) | Cho phép 8 robot trả hàng song song |
| Trạm sạc (`capacity=1`) | `4` (`CHARGER_1..4`) | **`8`** (`CHARGER_1..8`, giãn cách `3.0–4.0 m`) | Sức chứa sạc đồng thời 40% đội xe 20 robot |
| Ô đỗ chờ ngoài trục (`capacity=1`) | `5` (`WAIT_1..5`) | **`12`** (`WAIT_1..12`, giãn cách `2.0–2.5 m`) | **12 WAIT + 8 CHARGER = 20 ô ngoài trục chính -> 0 robot spawn trên trục chính!** |
| Tổng nút đồ thị / Tỷ lệ lấp đầy (20 robot) | `43` tổng (`27` hành lang) / `74%` | **`82` tổng (`48` hành lang) / `24.4%`** | Giảm 3× mật độ chiếm dụng nút |

### 2.3. Sinh đồng bộ tài sản & Không sửa mã nguồn lõi
Toàn bộ tài sản của `warehouse_large` được sinh tự động từ một nguồn chân lý duy nhất bằng:
```bash
python3 scripts/generate_warehouse_assets.py \
  --layout config/warehouse/warehouse_large_layout.yaml \
  --prefix warehouse_large
```
Các file được sinh đồng bộ và kiểm chứng tự động bằng `tests/test_warehouse_consistency.py::test_large_warehouse_assets_and_profiles_consistent`:
- `ros2_ws/src/amr_simulation/worlds/warehouse_large.sdf`
- `ros2_ws/src/amr_simulation/maps/warehouse_large.pgm` & `.yaml`
- `config/warehouse/warehouse_large_stations.yaml`
- `config/rmf/warehouse_large_nav_graph.yaml`
- Fleet profiles: `config/fleet/scale_10_large.yaml` (10 robot) và `config/fleet/stress_20_large.yaml` (20 robot).

**Không có bất kỳ thay đổi logic lõi nào** ở Nav2, AMCL, EKF, `amr_robot_agent`, `TaskEngine`, hay `EasyFullControl` để chạy kho mới — chỉ truyền tham số `warehouse_layout` / `fleet_profile`.

---

## 3. Bằng chứng Thực nghiệm So sánh (`20 m × 15 m` vs `36 m × 24 m`)

Tất cả các phép đo dưới đây thực hiện trên cùng commit `ed1b444`, cùng `seed=42`, cùng `warmup=12 s`, cùng `10` đơn giãn cách `6 s`, cùng cửa sổ đo `180 s`:

| Cấu hình | Engine | Layout | Robot | TF Check | Đơn xong / Đang chạy / Chờ / Lỗi | Throughput (task/min) | Delta Dist (m) | GT Collisions / Near | GT Min Dist (m) | RMF Itins / Negs | RTF | CPU (%) | RAM Peak (MiB) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `scale_10` | Lightweight | `20×15m` | 10 | `PASS` (11) | `5 / 2 / 3 / 0` | `1.67` | `231.20` | **`1 / 1`** | `0.006` | `114 / 3` | N/A | `36.9%` | `6496.1` |
| **`scale_10_large`** | Lightweight | **`36×24m`** | **10** | **`PASS` (11)** | **`4 / 4 / 2 / 0`** | **`1.33`** | **`388.87`** | **`0 / 0`** | **`1.546`** | `88 / 0` | N/A | `41.4%` | `6280.6` |
| **`scale_10_large`** | **Gazebo** | **`36×24m`** | **10** | **`PASS` (30)** | **`1 / 6 / 3 / 0`** | `0.33` | **`276.19`** | **`0 / 0`** | **`1.466`** | **`84 / 1 (1 ok)`** | **`0.853`** | **`92.6%`** | `12188.0` |
| `stress_20` | Lightweight | `20×15m` | 20 | `PASS` (21) | **`0 / 4 / 6 / 0`** | **`0.00`** | `37.01` | **`6 / 10`** | `0.000` | `93 / 6 (0 ok)` | N/A | `41.1%` | `8797.8` |
| **`stress_20_large`** | Lightweight | **`36×24m`** | **20** | **`PASS` (21)** | **`4 / 4 / 2 / 0`** | **`1.33`** | **`387.60`** | **`0 / 0`** | **`1.498`** | **`206 / 0`** | N/A | **`36.7%`** | **`7027.1`** |

### Kết luận Mở rộng Quy mô
1. **Hiệu quả của thiết kế hình học `36 m × 24 m` ở 20 robot:** Giảm va chạm vật lý từ **`6` -> `0`**, tăng khoảng cách tối thiểu từ **`0.000 m` -> `1.498 m`**, tăng quãng đường vận hành **10.5×** (`37.0 m -> 387.6 m`), tăng thông lượng từ **`0.00` -> `1.33 tasks/min`**, giảm RAM đỉnh **`1.77 GiB`** (`8798 -> 7027 MiB`).
2. **Xác nhận Gazebo Physics 10 robot trong kho lớn (`scale_10_large`):** Vận hành sạch cả 10 stack Gazebo + AMCL + EKF + Nav2 + Open-RMF (`30` TF publishers PASS, AMCL RMSE `0.1041 m`, `0` va chạm GT, `min dist = 1.466 m`, `RTF = 0.853`), xác nhận trần CPU của máy ThinkPad P15 Gen 2 là **`~92.6%` CPU / `12.2 GiB` RAM ở 10 robot Gazebo** (do đó không chạy 20 robot Gazebo đồng thời trên laptop 8C/16T này).
