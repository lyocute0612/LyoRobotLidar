# Firmware thử nghiệm MicroROS cho LyoRobotLidar

Dự án ESP-IDF 5.1.2 cho bo Yahboom ESP32-S3. Firmware nhận `/cmd_vel`, chạy động học Mecanum và tính odometry từ bốn encoder. Mã dùng driver PWM, PCNT, IMU, pin, còi và servo trong bộ mẫu chính thức. [Mã mẫu Yahboom](https://drive.google.com/drive/folders/1Vp9qGsNR_A76mk58JC9xvXpZ0nmrffEy?usp=sharing) · [Sơ đồ bo](https://www.yahboom.net/study/MicroROS-Board/10603/)

## Sơ đồ dây

| Cổng | Yahboom mặc định, dây đang cắm | Sơ đồ Lyo trước khi đổi dây |
| --- | --- | --- |
| M1 | Trước trái | Sau trái |
| M2 | Sau trái | Sau phải |
| M3 | Trước phải | Trước trái |
| M4 | Sau phải | Trước phải |

Trái và phải tính theo mũi xe. Chọn sơ đồ tại **LyoRobotLidar → Motor connector order** trong `idf.py menuconfig`. Cùng bảng ánh xạ được dùng để gửi PWM, đọc xung và tính odometry. Với sơ đồ Lyo cũ, cấu hình mặc định đảo cùng lúc PWM và encoder của bánh trước trái và sau phải theo quy ước dấu trong driver mẫu. Chiều thực tế của giắc và encoder cần được kiểm tra trên xe. [Sơ đồ và mã điều khiển động cơ Yahboom](https://www.yahboom.net/study/MicroROS-Board/10785/)

## Điều khiển và dữ liệu

- Agent trên Pi dùng UART ở **921600 baud**, miền ROS **20**, node `/YB_Car_Node`. Có thể đổi baud và miền trong cấu hình biên dịch.
- `/cmd_vel` nhận tiến/lùi, trái/phải và xoay. Các giới hạn ban đầu là 0,12 m/s tịnh tiến và 0,35 rad/s xoay.
- `/odom_raw` dùng frame `odom_frame` và `base_footprint`. `/wheel_encoders` xuất bốn số đếm tích lũy có dấu theo thứ tự **trước trái, sau trái, trước phải, sau phải**. Sau khi khởi động lại, số đếm và pose tính từ mốc mới.
- `/wheel_encoder_ports` xuất số xung tích lũy theo đúng thứ tự giắc **M1, M2, M3, M4**, giữ dấu đọc từ mỗi cổng. Lyo dùng dữ liệu này trong bảng lái.
- `/encoder_fault_ports` báo các cổng thiếu xung khi bánh được yêu cầu quay. Bit 0 là M1, bit 1 là M2, bit 2 là M3 và bit 3 là M4.
- `/imu`, `/battery`, `/beep`, `/servo_s1` và `/servo_s2` theo tên topic của bo gốc. LiDAR S2 tiếp tục nối USB vào Pi và chạy driver riêng. ROS 2 nhận `/scan` từ driver đó. Firmware thử chỉ có đường truyền MicroROS nối tiếp và cấu hình qua ESP-IDF.
- Vòng điều khiển động cơ chạy độc lập với Agent. Mất lệnh 250 ms, giá trị không hữu hạn hoặc xung vượt giới hạn làm PWM về 0. Sau khi nhả khóa do lỗi, cần có lệnh 0 mới trước khi chạy lại.
- Nếu một bánh đáng lẽ đã tạo ít nhất bốn xung nhưng số đếm giữ nguyên ít nhất 350 ms, firmware ngắt PWM cả bốn bánh và giữ khóa lái tới lần khởi động bo tiếp theo. Kiểm tra cổng báo lỗi trước khi khởi động lại.

Giá trị ban đầu là **1.320 xung/vòng** theo encoder 11 vạch và hộp số 1:30 của động cơ 520, đường kính bánh **80 mm** và bán kính động học **180 mm**. Xác nhận nhãn động cơ, số xung, kích thước và dấu encoder trên xe trước khi hiệu chuẩn. [Thông số động cơ Yahboom](https://www.yahboom.net/study/MD520/14105/)

## Biên dịch trên Ubuntu

Tải `Samples.zip` từ mục **Firmware And Code**. Cài và kích hoạt ESP-IDF **v5.1.2** cho đích **ESP32-S3**, rồi mở terminal tại thư mục này. Các tệp biên dịch và thư viện của hãng nằm trong thư mục làm việc riêng. [Hướng dẫn Espressif](https://docs.espressif.com/projects/esp-idf/en/v5.1.2/esp32s3/get-started/linux-macos-setup.html)

```bash
python -m pip install ninja catkin-pkg 'empy==3.3.4' lark colcon-common-extensions
LYO_FW_WORK="$(mktemp -d)"
python prepare_vendor.py /duong/dan/Samples.zip "$LYO_FW_WORK/vendor"
export LYO_YAHBOOM_VENDOR="$LYO_FW_WORK/vendor"
export IDF_COMPONENT_MANAGER=0 CMAKE_BUILD_PARALLEL_LEVEL=3
idf.py -D IDF_TARGET=esp32s3 -B "$LYO_FW_WORK/build" \
  -D "SDKCONFIG=$LYO_FW_WORK/sdkconfig" build
```

Tệp ứng dụng tạo ra là `lyo_microros_x3.bin`. Cấu hình mô tả bộ nhớ flash 4 MB và bố cục phân vùng trong gói firmware gốc của hãng. Các lệnh trên chỉ tải phụ thuộc và biên dịch.

## Chạy mô phỏng trên Ubuntu

```bash
LYO_FW_TEST="$(mktemp -d)"
cc -std=c11 -O2 -Wall -Wextra -Werror -fsanitize=undefined \
  -I main main/drive_core.c tests/drive_sim.c -lm -o "$LYO_FW_TEST/drive_sim"
"$LYO_FW_TEST/drive_sim"
```

Bài thử dùng vòng điều khiển C của firmware với mô hình động cơ và xung encoder trên Ubuntu. Các trường hợp gồm tiến/lùi, trái/phải, xoay hai chiều, hai sơ đồ dây, tràn bộ đếm, encoder đảo dấu, lệnh không hợp lệ và dừng khi mất lệnh.

Biên dịch và mô phỏng xác nhận logic phần mềm. UART, cổng động cơ, cảm biến, hệ số và khả năng dừng vẫn cần đo trên bo và xe thật trước khi sử dụng firmware này.
