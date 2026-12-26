# Tăng tốc GPU NVIDIA & Tối ưu Giảm tải CPU (`warehouse_amr_system`)

Tài liệu này trình bày kết quả audit phần cứng, thiết kế kiến trúc GPU offloading (Headless EGL + Interactive 3D GUI), 3 profile vận hành an toàn và **kết quả đo thực tế so sánh CPU Headless vs NVIDIA GPU Headless** trên **ThinkPad P15 Gen 2** (`benchmarks/results/gpu_vs_cpu_benchmark.json`).

---

## 1. Audit phần cứng & Môi trường thực tế (ThinkPad P15 Gen 2)

| Thành phần | Thông số đo thực tế |
|---|---|
| **CPU** | Intel Core i7-11850H (8 nhân / 16 luồng @ 2.50 GHz) |
| **RAM** | 31.06 GiB |
| **GPU** | **NVIDIA RTX A3000 Laptop GPU** (**6144 MiB VRAM**) |
| **NVIDIA Driver / CUDA** | Driver `580.196.07` · CUDA `13.0` |
| **Docker GPU Runtime** | `nvidia` runtime & CDI (`nvidia.com/gpu=all`) đã sẵn sàng |
| **X11 Display** | `DISPLAY=:1`, `XAUTHORITY=/run/user/1000/gdm/Xauthority` |
| **OpenGL bên trong `warehouse_amr_ros` (GPU mode)** | `direct rendering: Yes` · `OpenGL renderer: NVIDIA RTX A3000 Laptop GPU/PCIe/SSE2` · `OpenGL 4.6.0 NVIDIA 580.196.07` |

---

## 2. Phân tích thành phần nào chạy trên GPU vs CPU

Theo đúng nguyên tắc kỹ thuật (không chuyển gượng ép các thành phần ROS 2/Nav2/RMF vốn viết cho CPU sang CUDA):

| Thành phần | Nơi thực thi | Lý do kỹ thuật |
|---|---|---|
| **Gazebo Harmonic 2D `gpu_lidar` (OGRE2)** | **NVIDIA RTX A3000 GPU** (EGL headless hoặc GLX GUI) | URDF (`amr_diff_drive.urdf.xacro`) dùng cảm biến `type="gpu_lidar"` + `<render_engine>ogre2</render_engine>`. Trước Phase 7.2 bị ép chạy CPU software (`LIBGL_ALWAYS_SOFTWARE=1` -> Mesa `llvmpipe`). Nay chạy trực tiếp trên GPU thông qua `docker/10_nvidia.json` (`libEGL_nvidia.so.0`). |
| **Gazebo Harmonic 3D GUI Viewport (OGRE2)** | **NVIDIA RTX A3000 GPU** (GLX + PRIME offload) | Giải quyết triệt để lỗi màn hình đen và giải phóng hoàn toàn CPU khỏi việc rasterize cảnh 3D (`gz sim gui` ~300 MiB VRAM). |
| **Web Dashboard (`LiveMapCanvas`)** | **Browser Hardware-Accelerated Dual-Layer Canvas 2D** | Pre-render lớp nền tĩnh lên offscreen canvas + vòng lặp `requestAnimationFrame` 60 FPS tách biệt khỏi React state -> chi phí < 1–2 ms/frame, đạt 60 FPS thực tế mà không cần thêm WebGL dependency. |
| **ODE Physics, Nav2, AMCL, EKF, Open-RMF, CycloneDDS** | **CPU** (được tối ưu tần số) | Các stack chính thức trên ROS 2 Jazzy vận hành ổn định nhất trên CPU; giảm tải nhờ sensor rate hợp lý (`lidar_rate_hz: 6–10 Hz`, `imu_rate_hz: 30–40 Hz`, `local_costmap: 4 Hz`, `global_costmap: 1 Hz`, `always_send_full_costmap: false`, `controller_hz: 8 Hz`). |

---

## 3. Khắc phục nút thắt EGL Headless trong Docker

Phát hiện quan trọng trong quá trình audit:
- NVIDIA Container Toolkit đã mount sẵn `libEGL_nvidia.so.0` và `libGLX_nvidia.so.0` vào container `ros:jazzy`, **nhưng thư mục `/usr/share/glvnd/egl_vendor.d/` chỉ có `50_mesa.json`**, thiếu `10_nvidia.json`.
- Khi thêm manifest chuẩn `docker/10_nvidia.json` và mount read-only vào `/usr/share/glvnd/egl_vendor.d/10_nvidia.json` trong `docker/compose.gpu.yaml` và `docker/compose.gui.yaml`:
  - `gz sim -r -s --headless-rendering` tự động attach vào **NVIDIA RTX A3000** (`75–108 MiB VRAM`) ngay cả khi **không mở GUI / không cần X11**.
  - Kiểm chứng thực tế `ros2 topic hz /robot_01/scan`: **`10.001 Hz`** với độ lệch chuẩn **`0.00021 s`** (0.21 ms jitter).

---

## 4. Ba Profile Vận hành & Lệnh Makefile Copy-Paste

Không sửa driver host, không thay đổi Docker daemon, hoàn toàn cách ly khỏi các dự án Docker khác.

| Profile | Lệnh Makefile | Overlay Docker | Khi nào nên dùng |
|---|---|---|---|
| **1. CPU-Compatible Headless (Fallback mặc định)** | `make up`, `make demo-1`, `make demo-5` | `docker/compose.yaml` (`LIBGL_ALWAYS_SOFTWARE=1`) | Máy không có GPU NVIDIA hoặc môi trường CI/headless thuần CPU. |
| **2. NVIDIA GPU Headless (EGL Accelerated)** | `make up-gpu`, `make demo-1-gpu`, `make demo-5-gpu`, `make scale-10-gpu` | `compose.yaml` + `compose.gpu.yaml` | **Khuyến nghị cho vận hành/benchmark/soak test:** tắt GUI để tiết kiệm tài nguyên, vẫn offload toàn bộ `gpu_lidar` sang RTX A3000. Tự động fallback về CPU nếu không phát hiện GPU. |
| **3. NVIDIA GPU GUI (3D Interactive Viewport)** | `make up-gui`, `make demo-1-gui`, `make demo-5-gui` | `compose.yaml` + `compose.gui.yaml` | Quan sát trực quan 3D kho hàng, kệ hàng và robot di chuyển trong Gazebo Harmonic. |

### Lệnh kiểm tra nhanh GPU & giám sát tài nguyên
```bash
# 1. Kiểm tra NVIDIA driver, Docker runtime, OpenGL và X11 (chỉ đọc)
make check-gpu

# 2. Chạy 5 robot Gazebo tận dụng NVIDIA GPU (không mở GUI)
make demo-5-gpu

# 3. Chạy 5 robot Gazebo với cửa sổ 3D GUI trên NVIDIA GPU
make demo-5-gui

# 4. Chạy 10 robot Gazebo trên bản đồ kho lớn 36m x 24m với NVIDIA GPU
make scale-10-gpu

# 5. Giám sát GPU utilization & VRAM thực tế từ host
watch -n 1 nvidia-smi
```

---

## 5. Kết quả Benchmark thực đo: CPU Headless vs NVIDIA GPU Headless

**Điều kiện so sánh công bằng tuyệt đối (`scripts/run_gpu_benchmark.py`):**
- Cùng seed (`seed = 42`), cùng bản đồ (`warehouse_sorting` cho 1–5 robot; `warehouse_large` cho 10–20 robot), cùng số lượng nhiệm vụ, cùng warm-up (`8s`), cùng cửa sổ đo (`45s`), cùng cấu hình cảm biến.
- Dữ liệu gốc lưu tại `benchmarks/results/gpu_vs_cpu_benchmark.json`.

| Quy mô | Chế độ | Trạng thái | Boot (s) | RTF | CPU Avg / Peak (%) | RAM Avg / Peak (GB) | GPU Util Avg / Peak (%) | VRAM (MiB) | Va chạm (Center / OBB) | RMF Itineraries |
|---|---|---|---|---|---|---|---|---|---|---|
| **1 robot** (`dev_1`) | CPU Headless (`llvmpipe`) | OK | 8.0 | 1.001 | 10.7 / 14.7 | 4.94 / 5.15 | 0.0 / 0.0 | 15 | 0 / 0 | 4 |
| **1 robot** (`dev_1`) | **NVIDIA GPU Headless** | **OK** | **8.0** | **0.998** | **7.2 / 7.5** (**-32.7% avg, -49.0% peak**) | **4.87 / 4.89** | **1.0 / 1.0** | **100** | **0 / 0** | **4** |
| **5 robots** (`standard_5`) | CPU Headless (`llvmpipe`) | OK | 13.0 | 0.999 | 37.4 / 41.1 | 6.60 / 6.86 | 0.0 / 0.0 | 15 | 0 / 0 | 29 |
| **5 robots** (`standard_5`) | **NVIDIA GPU Headless** | **OK** | **13.0** | **0.999** | **34.5 / 35.4** (**-7.8% avg, -13.9% peak**) | **6.52 / 6.56** | **2.7 / 5.0** | **104** | **0 / 0** | **24** |
| **10 robots** (`scale_10_large`) | CPU Headless (`llvmpipe`) | **FAILED_BOOT** (>150s CPU saturation) | — | — | — | — | — | — | — | — |
| **10 robots** (`scale_10_large`) | **NVIDIA GPU Headless** | **OK (Unlocked!)** | **35.6** | **0.848** | **96.0 / 99.9** | **10.26 / 10.35** | **5.0 / 11.0** | **108** | **0 / 0** | **38** |
| **20 robots** (`stress_20_large`) | CPU Headless (`llvmpipe`) | FAILED_BOOT (>220s) | — | — | — | — | — | — | — | — |
| **20 robots** (`stress_20_large`) | NVIDIA GPU Headless | FAILED_BOOT (>220s) | — | — | — | — | — | — | — | — |

### Phân tích kỹ thuật trung thực từ số liệu đo
1. **1–5 robot Gazebo:** GPU offloading giảm trực tiếp **32.7% CPU trung bình (49% CPU đỉnh)** ở 1 robot và **13.9% CPU đỉnh** ở 5 robot, duy trì **RTF = 0.999**, giảm RAM tiêu thụ (~0.3 GB peak do bỏ Mesa software framebuffer trên RAM hệ thống), 0 va chạm.
2. **10 robot Gazebo (`warehouse_large` 36m × 24m):** Đây là cải thiện mang tính bước ngoặt — chế độ CPU software (`llvmpipe`) **không thể khởi động kịp toàn bộ 10 robot trong 150s**, trong khi chế độ **NVIDIA GPU Headless EGL khởi động đủ 10 robot Gazebo + 10 Nav2 + 10 AMCL + 10 EKF + Open-RMF chỉ trong 35.6 giây**, đạt **RTF = 0.848**, 0 va chạm (`min_inter_robot_dist = 1.491 m`) và chỉ tốn 108 MiB VRAM (5–11% GPU).
3. **Giới hạn vật lý ở 20 robot Gazebo trên laptop 8 nhân:** Ở 10 robot, GPU mới chỉ dùng 5–11% nhưng CPU đã chạm 96% do 10 stack Nav2 + 10 AMCL + 10 EKF + DDS chạy trên CPU. Vì vậy ở 20 robot full-physics Gazebo, nút thắt là **CPU (Nav2/AMCL/EKF/DDS)** chứ không còn là GPU; quy mô 20 robot trên ThinkPad P15 Gen 2 cần dùng `SIM_ENGINE=lightweight` (`make scale-20 SIM_ENGINE=lightweight`) hoặc chạy phân tán nhiều máy / workstation 16–32 nhân CPU.
