# Kiểm tra phần mềm ngày 06/12/2026

Các kiểm tra trong đợt này chạy trên Ubuntu bằng xe ảo, ảnh mẫu và bản đồ đã lưu. Xe thật đang tắt; không nạp firmware, không chạy động cơ thật và không thay đổi giới hạn tốc độ Nav2.

| Phần | Kết quả | Giới hạn kiểm tra |
| --- | --- | --- |
| Kiểm tra Python | 33 bài kiểm tra đạt | Giao thức, phiên lái, thời hạn mất lệnh, dữ liệu trễ, MicroROS, bộ điều khiển hỗ trợ, mô phỏng và RGB 3D |
| Firmware | Mô phỏng C đạt, ESP-IDF 5.1.2 biên dịch thành công | Chưa nạp bản mới lên ESP32-S3 |
| M2 khựng tạm thời | Khựng 400 ms ở 5 cm/s rồi có xung trở lại không khóa; kẹt kéo dài và nhiễu qua lại một xung vẫn khóa | Đây là xung mô phỏng; chưa xác nhận vượt gờ thật |
| Giới hạn dừng | Mất lệnh 250 ms, thiếu tiến triển ở tốc độ bánh từ 12 cm/s giữ ngưỡng 350 ms, lệnh 0 ngắt PWM | Quãng đường dừng thực phụ thuộc tải, sàn và nguồn |
| Tốc độ lái tay | Xe ảo đạt các mức 5, 15, 25 cm/s; đổi mức nhả hướng đang giữ | Ngang giới hạn 12 cm/s; chưa đo ba mức với xe thật trong đợt này |
| Camera + lái | Cùng hiển thị ở cửa sổ 1160 × 760 và 1024 × 768; ảnh tiếp tục cập nhật khi giữ hướng | Ảnh trong bài thử là camera phòng ảo |
| Mất camera | Dừng và khóa lái; ảnh trở lại không tự chạy lại; ảnh cũ và ảnh có giờ tương lai bị từ chối | Bài thử GTK và ROS dùng đầu nối thực của ứng dụng với bo ảo |
| Kết nối Pi/bo | Tự mở đầu nối, bấm lại không tạo trùng, dùng lại đầu nối có sẵn, đóng đầu nối thuộc app và báo hết thời gian chờ | Dùng node MicroROS ảo, chưa xác nhận đường truyền Wi-Fi thực trong đợt này |
| SLAM 2D | Quét, lưu checkpoint, mở và quét tiếp đạt | Phòng giả lập |
| Lưu bản đồ → Tính đường | Lưu bằng nút Lưu hoặc Dừng và lưu, bấm lối tắt để dùng đúng tệp và tự mở Nav2; đổi bản đồ đang chạy, bấm trùng, hủy bằng Dừng tất cả và từ chối ảnh bản đồ bị thiếu đạt | GTK, SLAM và Nav2 trong phòng giả lập; không phát lệnh di chuyển |
| AMCL và Nav2 | Tính đường, tới một đích và lần lượt qua hai điểm đạt | Chỉ xe ảo; chưa cho xe thật tự chạy |
| RTAB-Map 3D | Dựng lớp RGB riêng, lưu và mở lại đạt; bản đồ thật đã lưu giữ nguyên checksum | Mẫu phòng ảo tăng từ 1.692 lên 10.296 điểm; bản đồ cũ thực tế từ 189 lên 1.079 điểm với cấu hình hiển thị mới. Không suy ra độ đầy đủ của một phòng từ số điểm này |
| Trình xem RGB | Giữ đúng màu, đọc FLOAT32/UINT32 ở hai thứ tự byte, xử lý đệm mỗi hàng và điểm không hợp lệ, che khuất đạt | Tối đa 120.000 điểm hiển thị; vẫn là đám mây điểm, chưa phải mesh phủ ảnh |
| ORB-SLAM2 | Tạo 2.120 điểm có màu và lưu PCD, OctoMap đạt | RGB-D phòng ảo |
| Vạch, màu, QR | Tìm được vạch, đo mục tiêu màu 1,24 m với depth đồng bộ, đọc hai QR; bỏ qua depth lệch thời gian và xóa kết quả khi mất mục tiêu | Ảnh mẫu và luồng ROS |
| KCF | Theo dõi mục tiêu di chuyển, đặt lại vùng chọn và mất mục tiêu đạt | Ảnh mẫu |
| MediaPipe | Tìm được tay 21 điểm, mặt 478 điểm, tư thế 33 điểm | Ảnh mẫu; cần kiểm tra góc nhìn thực tế của camera trên xe |
| YOLO | Tìm được xe buýt và người trên ảnh mẫu; luồng kết quả hiển thị trong app | Chưa đánh giá độ chính xác theo môi trường sử dụng thực |
| Hỏi Lyo | Khởi động mô hình và trả lời đúng kích thước ảnh từ trạng thái app | Chạy tại chỗ trên Ubuntu, không điều khiển xe |

## Trước khi áp dụng bản firmware mới

Giữ bản sao firmware đang dùng. Khi sẵn sàng thử phần cứng, cần xác nhận vị trí xe, nạp bản đã biên dịch rồi kiểm tra encoder/IMU lúc đứng yên trước khi cấp lệnh. Kiểm tra tốc độ thực, điện áp khi có tải, quãng đường dừng và M2 khi qua gờ theo từng bước. Chưa kết luận lỗi M2 chỉ do phần mềm: bánh bị khựng cũng có thể liên quan lực tải, giắc, cơ khí hoặc nguồn.

Hướng dẫn chạy lại bài kiểm tra Python, giao diện và firmware nằm trong README. Tài liệu này ghi kết quả đã quan sát, không thay thế các bước xác nhận xe thật.
