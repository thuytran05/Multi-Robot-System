# Hướng dẫn Khắc phục Lỗi Gazebo GUI Màn hình Đen & Đồ họa 3D (Gazebo Harmonic + Docker + NVIDIA)

Tài liệu này ghi nhận kết quả điều tra thực nghiệm trên **ThinkPad P15 Gen 2** (`Intel Core i7-11850H`, `NVIDIA RTX A3000 Laptop GPU 6 GiB`, Driver `580.196.07`, Ubuntu + X11 `DISPLAY=:1`) và phương án khắc phục triệt để lỗi **Gazebo GUI mở lên bị màn hình đen**.

---

## 1. Nguyên nhân gốc của lỗi Gazebo GUI màn hình đen

Qua kiểm tra thực tế trên Docker container `warehouse_amr_ros` (`ros:jazzy` + Gazebo Harmonic + OGRE2), lỗi màn hình đen do **4 nguyên nhân đồng thời**:

1. **Thiếu `XAUTHORITY` và `/dev/dri` trong `docker/compose.gui.yaml`:**
   - Ubuntu GDM trên `DISPLAY=:1` yêu cầu xác thực X11 cookie qua `$XAUTHORITY` (`/run/user/1000/gdm/Xauthority`). Khi chỉ mount `/tmp/.X11-unix` mà không truyền `XAUTHORITY` và `/dev/dri`, GLX direct rendering bị từ chối hoặc tạo context rỗng.
2. **Thiếu biến môi trường NVIDIA PRIME / GLX Render Offload trên laptop hybrid (Intel + NVIDIA):**
   - Thiếu `__NV_PRIME_RENDER_OFFLOAD=1`, `__GLX_VENDOR_LIBRARY_NAME=nvidia`, `QT_X11_NO_MITSHM=1` và `OGRE_RTT_MODE=Copy` khiến Qt5 + OGRE2 mở cửa sổ nhưng viewport không vẽ được frame buffer lên X11.
3. **Thiếu file ICD manifest `/usr/share/glvnd/egl_vendor.d/10_nvidia.json` trong container:**
   - NVIDIA Container Toolkit đã mount sẵn `libEGL_nvidia.so.0` và `libGLX_nvidia.so.0`, nhưng thư mục `/usr/share/glvnd/egl_vendor.d/` bên trong container chỉ chứa `50_mesa.json`. Điều này khiến EGL (`gz sim -r -s --headless-rendering` và OGRE2 sensor rendering) bị fallback về Mesa CPU `llvmpipe` hoặc lỗi khởi tạo EGL.
4. **File SDF kho (`warehouse_sorting.sdf`, `warehouse_large.sdf`) chưa khai báo `<scene>` và `<gui>` `<camera_pose>`:**
   - Khi thiếu `<gui>` `MinimalScene` và góc nhìn camera mặc định, Gazebo Harmonic đặt camera gần gốc tọa độ `(0, 0)` hướng thẳng vào tường bao phía Nam (`wall_south`) hoặc vùng tối, khiến người dùng tưởng cảnh không tải được.

---

## 2. Giải pháp đã triển khai (Không cài lại driver, không sửa cấu hình host)

Toàn bộ bản sửa lỗi được đóng gói gọn trong repo dự án `warehouse_amr_system`:

1. **`docker/10_nvidia.json`:** Đóng gói manifest GLVND EGL chính thức trỏ tới `libEGL_nvidia.so.0`, được mount read-only vào `/usr/share/glvnd/egl_vendor.d/10_nvidia.json` trong cả `docker/compose.gpu.yaml` và `docker/compose.gui.yaml`.
2. **`docker/compose.gui.yaml`:**
   - Truyền `DISPLAY=${DISPLAY:-:1}`, `XAUTHORITY=/tmp/.docker.xauth` (mount read-only từ `$XAUTHORITY`), `/tmp/.X11-unix`, và `/dev/dri:/dev/dri`.
   - Bật `LIBGL_ALWAYS_SOFTWARE=0`, `NVIDIA_VISIBLE_DEVICES=all`, `NVIDIA_DRIVER_CAPABILITIES=all`, `__NV_PRIME_RENDER_OFFLOAD=1`, `__GLX_VENDOR_LIBRARY_NAME=nvidia`, `OGRE_RTT_MODE=Copy`, `QT_X11_NO_MITSHM=1`.
3. **`scripts/generate_warehouse_assets.py` -> `warehouse_sorting.sdf` & `warehouse_large.sdf`:**
   - Bổ sung `<scene>` ánh sáng môi trường (`ambient 0.65 0.65 0.68`, `shadows false`) và block `<gui fullscreen="0">` với `MinimalScene` (`ogre2`), `InteractiveViewControl`, `CameraTracking`, `WorldControl`, `WorldStats`, cùng `camera_pose` nâng cao nhìn bao quát toàn bộ kho hàng 3D, kệ hàng, trạm và robot.
4. **Lệnh Makefile một bước (có tự động kiểm tra GPU & fallback an toàn):**
   - `make check-gpu`: kiểm tra driver, runtime, OpenGL/GLX, X11 ở chế độ chỉ đọc.
   - `make demo-1-gui`: chạy 1 robot với Gazebo 3D GUI trên NVIDIA GPU.
   - `make demo-5-gui`: chạy 5 robot với Gazebo 3D GUI trên NVIDIA GPU.
   - `make demo-5-gpu`: chạy 5 robot headless nhưng vẫn tận dụng NVIDIA RTX A3000 qua EGL.
   - `make demo-5`: fallback CPU headless (`LIBGL_ALWAYS_SOFTWARE=1`), tương thích mọi máy không có GPU.

---

## 3. Bằng chứng xác minh thực tế trên ThinkPad P15 Gen 2

- **`glxinfo -B` bên trong `warehouse_amr_ros`:**
  - `direct rendering: Yes`
  - `OpenGL vendor string: NVIDIA Corporation`
  - `OpenGL renderer string: NVIDIA RTX A3000 Laptop GPU/PCIe/SSE2`
  - `OpenGL core profile version string: 4.6.0 NVIDIA 580.196.07`
- **`nvidia-smi` khi chạy `make demo-5-gui`:**
  - `gz sim server`: **79 MiB VRAM** (GPU-accelerated `gpu_lidar`)
  - `gz sim gui`: **300 MiB VRAM** (GPU-accelerated OGRE2 3D viewport)
  - Tổng GPU Util: **30%**, VRAM: **450 MiB / 6144 MiB**, RTF: **100.00%**
- **Ảnh chụp cửa sổ X11 thực tế (`benchmarks/results/gazebo_gui_5robots_live.png`):**
  - Hiển thị đầy đủ cửa sổ `Gazebo Sim` `1200×1000`, tường bao, 6 kệ hàng, các trạm Inbound/Sorting/Charger/Waiting, vật cản pallet, robot di chuyển trực tiếp trên lối đi và thanh `WorldControl` / `WorldStats` (`100.00%`).

---

## 4. Lệnh chạy nhanh & Xử lý sự cố thường gặp

### Chạy Gazebo GUI với 1 hoặc 5 robot
```bash
# Kiểm tra sẵn sàng GPU & X11
make check-gpu

# Chạy 1 robot có giao diện Gazebo 3D
make demo-1-gui

# Chạy 5 robot có giao diện Gazebo 3D
make demo-5-gui
```

### Trường hợp máy dùng Wayland hoặc không tìm thấy `XAUTHORITY`
1. Kiểm tra trên host:
   ```bash
   echo "DISPLAY=$DISPLAY XAUTHORITY=$XAUTHORITY"
   ```
2. Nếu gặp lỗi `Authorization required, but no authorization protocol specified`:
   ```bash
   xhost +local:docker
   make demo-5-gui
   ```
   *(Sau khi chạy xong có thể thu hồi quyền bằng `xhost -local:docker`.)*

### Trường hợp máy không có GPU NVIDIA (chỉ dùng CPU)
Hệ thống tự động fallback hoặc người dùng có thể chạy trực tiếp chế độ headless tương thích CPU:
```bash
make demo-5
```
*Lưu ý hiệu năng:* Khi chạy CPU software rendering (`LIBGL_ALWAYS_SOFTWARE=1`), `gpu_lidar` chạy trên Mesa `llvmpipe` nên tốn CPU hơn đáng kể ở quy mô 10–20 robot so với chế độ `make demo-5-gpu` / `make scale-10-gpu`. Không làm ảnh hưởng headless mode hay các Docker project khác.
