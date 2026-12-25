# Hướng dẫn Sử dụng Hệ thống (User Guide)

## 1. Truy cập Trung tâm Điều hành (Web Dashboard)
Sau khi chạy `make demo-5` (hoặc `make demo-1`), mở trình duyệt tại:
- **Web Dashboard:** `http://127.0.0.1:15173`
- **Backend API Docs (Swagger):** `http://127.0.0.1:18080/docs`

## 2. Chức năng 9 Trang Quản trị
1. **Overview:** Tổng quan KPI toàn đội (số robot hoạt động, đơn hàng hoàn thành/đang chạy/đang chờ, xung đột giao thông, CPU/RAM host), bản đồ thu nhỏ và luồng sự kiện mới nhất.
2. **Live Map:** Bản đồ kho `20 m × 15 m` theo thời gian thực hiển thị tường, kệ hàng, hành lang hẹp (nét đứt cam), các trạm Inbound/Sorting/Charger/Waiting, vị trí & hướng từng robot, tuyến đường dự kiến, điểm đích, vùng bị khóa an toàn. Nhấp vào bất kỳ robot nào để mở bảng thanh tra chi tiết và nút điều khiển nhanh.
3. **Robot Management:** Bảng chi tiết từng robot (SOC pin, điện áp, trạng thái điều hướng, TF localization, tốc độ, quãng đường, thời gian chờ) cùng các nút thực tế: `Stop` (Software Stop), `Resume`, `Charge` (điều về trạm sạc), và `Test 20%` (giả lập tụt pin để kiểm thử tự động đi sạc).
4. **Task Management:**
   - **Tạo đơn thủ công:** Chọn trạm lấy hàng (`INBOUND_1..3`), trạm phân loại đích (`SORTING_A..D`), độ ưu tiên (`1..4`) và mã kiện hàng (tùy chọn).
   - **Tạo đơn tự động (WMS):** Bật/tắt chế độ sinh đơn tự động với chu kỳ (giây) và `seed` tái lập.
   - **Điều khiển hàng đợi:** Tạm dừng (`Pause`), tiếp tục (`Resume`), hoặc hủy (`Cancel`) đơn hàng trực tiếp.
5. **Traffic Management:** Theo dõi các xung đột đang xảy ra, robot đang giữ khóa hành lang hẹp (mutex), vùng bị khóa do robot dừng/lỗi, tổng số deadlock đã gỡ và số va chạm.
6. **Charging Management:** Theo dõi trạng thái trống/đang dùng của 4 trạm sạc (`CHARGER_1..4`) và mức pin của toàn đội.
7. **Analytics:** Các chỉ số đo thực tế theo thời gian (tỷ lệ thành công, thời gian hoàn thành trung bình, tổng quãng đường, tổng thời gian chờ, CPU/RAM).
8. **Event Logs:** Nhật ký sự kiện trực tiếp có bộ lọc theo danh mục (`TASK`, `TRAFFIC`, `CHARGING`, `SAFETY`, `SYSTEM`).
9. **Settings:** Hiển thị cấu hình đang chạy (`profile`, `ROS_DOMAIN_ID`, `sim_engine`, Open-RMF), cảnh báo an toàn giữa Software Stop và Hardware E-Stop, và ghi rõ các tính năng bị vô hiệu hóa thuộc giai đoạn sau.

## 3. Điều khiển An toàn
- **Stop Fleet (SW):** Dừng ngay toàn bộ robot trong mô phỏng bằng phần mềm và giữ khóa vùng chiếm dụng của chúng.
- **Resume Fleet:** Cho phép đội xe tiếp tục hoạt động.
- **Lưu ý:** Software Stop chỉ áp dụng trong mô phỏng và điều khiển tầng cao, **không thay thế** nút E-Stop phần cứng khi triển khai robot thật.
