# Hướng dẫn Vận hành Gazebo Harmonic Server/GUI Độc lập (Phase 7.6)

Tài liệu này hướng dẫn cách vận hành **Gazebo Harmonic 8.16.0** theo kiến trúc tách rời **Physics Server (`gz sim -r -s`)** và **GUI Client (`gz sim -g`)** giống dự án ROS 2 / Linorobot2 cũ (`thuytran05/ws`), cho phép **mở/đóng Gazebo GUI bất kỳ lúc nào trong lúc mô phỏng đang chạy** mà không dừng vật lý, không mất đơn hàng và không khởi động lại đội robot.

---

## 1. Đối chiếu Kiến trúc Gazebo: Dự án Cũ (`thuytran05/ws`) vs `warehouse_amr_system`

| Hạng mục | Dự án cũ (`thuytran05/ws` — Linorobot2) | `warehouse_amr_system` (Trước 7.6) | `warehouse_amr_system` (Sau Phase 7.6) |
| --- | --- | --- | --- |
| **Phân phối Gazebo** | Modern `ros_gz_sim` (`gz sim`, SDF 1.8) | Gazebo Harmonic `8.16.0` (`ros_gz_sim`) | **Giữ nguyên Gazebo Harmonic `8.16.0`** (không downgrade ROS 2 Jazzy / Nav2 / Open-RMF) |
| **Cách khởi chạy Server** | `gz sim -r -s <world>` | `gz sim -r <world>` (gộp chung với GUI) | **`gz sim -r -s --headless-rendering <world>`** (luôn độc lập, `gpu_lidar` dùng NVIDIA EGL) |
| **Cách khởi chạy GUI** | `gz sim -g` (tiến trình riêng) | Gộp trong server (đóng GUI = chết physics) | **`gz sim -g --gui-config <cfg>`** (tiến trình riêng, bật/tắt tự do qua `make gazebo-gui` / `make gazebo-gui-stop`) |
| **Bố cục giao diện GUI** | Mặc định quen thuộc (`EntityTree`, `ComponentInspector`, `TransformControl`, `WorldControl`, `WorldStats`) | Custom `<gui>` tối giản trong SDF (bị mất Entity Tree & Inspector) | **Khôi phục bố cục mặc định quen thuộc** qua [`config/gazebo/gui_balanced.config`](../config/gazebo/gui_balanced.config) & [`gui_high.config`](../config/gazebo/gui_high.config), bỏ custom `<gui>` trong SDF |
| **Cô lập Transport** | Mặc định | Chưa gắn `GZ_PARTITION` tường minh | **`GZ_PARTITION=warehouse_amr_77`** + `ROS_DOMAIN_ID=77` (cô lập tuyệt đối khỏi `airport_guide_*` và `thuytran05/ws`) |
| **Tốc độ cập nhật Scene** | 60 Hz mặc định | 60 Hz mặc định | `SceneBroadcaster` **`30 Hz`** (`<state_hertz>30</state_hertz>`, `<dynamic_pose_hertz>30</dynamic_pose_hertz>`) — mượt 30 FPS mà giảm mạnh tải CPU/GUI, giữ nguyên vật lý `250 Hz` |

---

## 2. Các Lệnh Vận hành Copy-Paste (Khuyến nghị)

```bash
# 1. Khởi động 5 robot + Gazebo Physics Server trên kho warehouse_large (36m x 24m)
#    (Chế độ GPU headless mặc định, SẴN SÀNG gắn GUI bất kỳ lúc nào mà không cần restart container)
make demo-5-gpu

# 2. Khi cần quan sát 3D -> gắn Gazebo GUI vào mô phỏng ĐANG CHẠY (không mất đơn hàng):
make gazebo-gui                     # Profile Balanced (mặc định, nhẹ CPU, đủ Entity Tree & Inspector)
make gazebo-gui GUI_QUALITY=high    # Profile High (đầy đủ thanh công cụ Shapes, Lights, CopyPaste)

# 3. Khi không cần nhìn 3D nữa -> đóng CHỈ cửa sổ GUI (physics, robot, RMF & Dashboard tiếp tục chạy!):
make gazebo-gui-stop

# 4. Hoặc khởi động ngay 5 robot kèm mở sẵn Gazebo GUI:
make demo-5-gui

# 5. Chế độ 1 robot debug:
make demo-1-gpu     # hoặc make demo-1-gui

# 6. Tắt/bật vật cản động người đi bộ (pedestrian_large_01):
make demo-5-gpu ENABLE_PEDESTRIAN=false   # Tắt người đi bộ (mặc định là true)

# 7. Kiểm tra trạng thái Server & GUI:
bash scripts/gazebo_gui.sh status

# 8. Dừng sạch toàn bộ mô phỏng (không ảnh hưởng Docker project khác):
make stop-sim
```

### Bảo vệ an toàn tích hợp trong `scripts/gazebo_gui.sh`
- Nếu chưa có Gazebo Physics Server (`gz sim -r -s`) đang chạy -> báo lỗi rõ ràng, **không tạo server trùng**.
- Nếu Gazebo GUI đã đang chạy -> báo `already attached`, **không mở trùng cửa sổ GUI thứ 2**.
- Đóng cửa sổ Gazebo GUI (bằng nút `X` hoặc `make gazebo-gui-stop`) chỉ gửi `SIGINT` tới tiến trình `gz sim -g`; **Gazebo server giữ nguyên PID, toàn bộ 5 robot, Open-RMF, Nav2, đơn hàng đang giao và Dashboard tiếp tục chạy liền mạch**.

---

## 3. Benchmark Thực tế: Headless Server -> Mở GUI Trực tiếp -> Đóng GUI

Đo liên tục trên **cùng 1 phiên 5 robot Gazebo Harmonic (`standard_5`, `warehouse_large` 36m × 24m, NVIDIA RTX A3000 Laptop GPU, 3 đơn hàng đang vận hành đồng thời, `pedestrian_large_01` ON)** mà **không khởi động lại mô phỏng** ([`benchmarks/results/phase76_headless_vs_gui_bench.json`](../benchmarks/results/phase76_headless_vs_gui_bench.json)):

| Chỉ số thực đo | Pha A — Headless Server (30s) | Pha B — Mở GUI Trực tiếp (`balanced`, 30s) | Pha C — Đóng GUI (`gazebo-gui-stop`, 30s) | Ghi chú |
| --- | ---: | ---: | ---: | --- |
| **Gazebo Server PIDs** | `16464, 16467` | `16464, 16467` | **`16464, 16467`** | **Không thay đổi PID, không mất đơn hàng** |
| **Gazebo RTF** | `0.999` | **`1.001`** | **`1.001`** | Giữ chuẩn thời gian thực 1:1 |
| **Host CPU Avg / Peak** | `48.9% / 50.7%` | **`57.7% / 59.2%`** | `44.5% / 46.3%` | Giảm sâu so với `74.2% avg / 98.9% peak` trước Phase 7.6 |
| **Project CPU Avg / Peak** | `40.9% / 42.4%` | **`51.7% / 52.6%`** | `41.3% / 42.2%` | Tăng chỉ `+10.8 pp` khi mở GUI rồi trở lại nguyên trạng khi đóng |
| **Project RAM Avg** | `3.01 GB` | `3.43 GB` | `3.12 GB` | Phẳng & giải phóng sạch `+0.31 GB` khi đóng GUI |
| **NVIDIA GPU Util Avg / Peak** | `4.5% / 5.0%` | **`26.8% / 28.0%`** | `0.0% / 0.0%` | Xác nhận `NVIDIA RTX A3000 Laptop GPU` (OpenGL 4.6, direct rendering) |
| **NVIDIA VRAM Peak** | `104.0 MiB` | **`397.0 MiB`** | **`104.0 MiB`** | Tự trả lại `~293 MiB` VRAM ngay khi đóng GUI |
| **`gz_sim_gui` CPU (core %)** | `0.0%` | `73.0%` *(4.56% máy 16T)* | `0.0%` | Tách biệt hoàn toàn khỏi `gz_sim_server` (`58.1%` core) |
| **`Xorg` / `Browser` / `Backend`** | `10.2% / 27.2% / 6.0%` | `10.2% / 26.9% / 5.0%` | `10.2% / 26.9% / 4.7%` | Dashboard mượt song song với Gazebo GUI |

Ảnh chụp thực tế giao diện Gazebo Harmonic quen thuộc (`Entity Tree`, `Component Inspector`, `Transform Control`, `World Control`, `100.00% RTF`, `pedestrian_large_01` giữa hành lang rộng `x = 18.0 m`): [`benchmarks/results/gazebo_gui_familiar_phase76.png`](../benchmarks/results/gazebo_gui_familiar_phase76.png).

---

## 4. Khắc phục Nhanh (Troubleshooting)

- **Nếu cửa sổ GUI không hiện lên trên desktop:** chạy `xhost +local:docker` trên host rồi chạy lại `make gazebo-gui`. Kiểm tra log tại `benchmarks/logs/gazebo_gui.log`.
- **Nếu máy không có GPU NVIDIA hoặc chạy qua SSH không có X11:** giữ chế độ `make demo-5` (CPU headless fallback) và theo dõi trực quan qua Dashboard Light Theme tại `http://127.0.0.1:15173`.
