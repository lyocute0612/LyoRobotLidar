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
- `/cmd_vel` nhận tiến/lùi, trái/phải và xoay. Firmware giới hạn độ lớn vận tốc tịnh tiến ở 0,25 m/s, ngang ở 0,12 m/s và xoay ở 0,35 rad/s. Giới hạn của Lyo và Nav2 được cấu hình riêng.
- Vòng điều khiển tăng tốc bánh theo thời gian, lọc tốc độ encoder và tăng dần PWM thay cho mức bù PWM cố định 50% của driver mẫu. Lệnh 0 và mất lệnh vẫn đưa PWM về 0 ngay ở vòng điều khiển tiếp theo.
- Khi bắt đầu quay, bánh chưa đạt 0,015 m/s được trợ lực khởi động ở mức sàn 40% PWM trong cửa sổ 220 ms đầu. PWM vẫn tăng theo giới hạn độ dốc. Trợ lực hết khi bánh đạt tốc độ này hoặc hết cửa sổ, và không được kéo dài do bánh thiếu xung. Khóa encoder và thời hạn mất lệnh vẫn được kiểm tra trước khi xuất PWM. Ở dải tốc độ bánh dưới 0,12 m/s, hệ số phản hồi tốc độ và tích phân tăng dần để bù tải. Các hệ số dải từ 0,12 m/s trở lên giữ theo cấu hình tốc độ đã có. Kết quả thử trên giá kê cần được đối chiếu thêm dưới tải trên sàn.
- `/odom_raw` dùng frame `odom_frame` và `base_footprint`. `/wheel_encoders` xuất bốn số đếm tích lũy có dấu theo thứ tự **trước trái, sau trái, trước phải, sau phải**. Sau khi khởi động lại, số đếm và pose tính từ mốc mới.
- `/wheel_encoder_ports` xuất số xung tích lũy theo đúng thứ tự giắc **M1, M2, M3, M4**, giữ dấu đọc từ mỗi cổng. Lyo dùng dữ liệu này trong bảng lái.
- `/encoder_fault_ports` báo các cổng thiếu xung khi bánh được yêu cầu quay. Bit 0 là M1, bit 1 là M2, bit 2 là M3 và bit 3 là M4.
- `/microros_health` xuất sáu số theo thứ tự nguyên nhân reset ESP-IDF, thời gian chạy (ms), trạng thái IMU (`0` đang khởi tạo, `1` sẵn sàng, `-1` lỗi), số lỗi executor, số lần đồng bộ giờ thất bại và lý do firmware chủ động reset trước đó (`0` không có, `1` khởi tạo ROS, `2` executor, `3` đồng bộ giờ).
- `/imu`, `/battery`, `/beep`, `/servo_s1` và `/servo_s2` theo tên topic của bo gốc. `/battery` gửi điện áp ước tính ở độ phân giải 0,1 V khoảng 20 lần/giây. LiDAR S2 tiếp tục nối USB vào Pi và chạy driver riêng. ROS 2 nhận `/scan` từ driver đó. Firmware thử chỉ có đường truyền MicroROS nối tiếp và cấu hình qua ESP-IDF.
- IMU lấy mẫu ở 100 Hz. Firmware chờ IMU báo sẵn sàng, đọc FIFO mỗi 5 ms và phát gia tốc theo m/s², tốc độ góc theo rad/s. Đường I²C dùng GPIO open-drain với thời hạn chờ và khôi phục bus khi SDA bị giữ thấp, tránh lỗi watchdog trong bộ xử lý ngắt I²C của ESP-IDF 5.1. Watchdog vẫn hoạt động.
- Lỗi executor hoặc đồng bộ giờ thu hồi lệnh lái. Firmware thử lại các lỗi ngắn trước khi khởi động lại bo vì lỗi kéo dài.
- Bộ đếm phần cứng lọc xung ngắn dưới 10 µs. Các số đếm trên `/wheel_encoder_ports` vẫn phản ánh các xung hợp lệ, kể cả khi bánh quay bằng tay lúc khóa lái.
- Vòng điều khiển động cơ chạy độc lập với Agent. Mất lệnh 250 ms, giá trị không hữu hạn hoặc xung vượt giới hạn làm PWM về 0. Sau khi nhả khóa do lỗi, cần có lệnh 0 mới trước khi chạy lại.
- Cờ `/encoder_fault_ports` có nghĩa bánh bị kẹt **hoặc** thiếu phản hồi; riêng cờ này không xác định được encoder hỏng. Phải có ít nhất hai xung tiến triển theo chiều lệnh mới xóa bộ đếm khựng; nhiễu qua lại một xung không che được bánh kẹt. Ngưỡng kỳ vọng bốn xung được tính từ tốc độ bánh đã qua giới hạn tăng tốc.
- Với tốc độ bánh từ 0,12 m/s, thời hạn không tiến triển vẫn là 350 ms. Ở dải 0,05–0,12 m/s, thời gian chờ tăng dần, tối đa 550 ms khi chạy bò, để chịu một lần tăng tải ngắn. Khi không tiến triển quá 200 ms, vòng điều khiển ngừng cộng tích phân dương để tránh tích lực khi bánh kẹt. Kẹt quá thời hạn vẫn ngắt cả bốn PWM và giữ khóa tới lần khởi động lại bo. Mất lệnh vẫn dừng sau 250 ms, không phụ thuộc khoảng chờ này.

Giá trị ban đầu là **1.320 xung/vòng** theo encoder 11 vạch và hộp số 1:30 của động cơ 520, đường kính bánh **80 mm** và bán kính động học **180 mm**. Xác nhận nhãn động cơ, số xung, kích thước và dấu encoder trên xe trước khi hiệu chuẩn. [Thông số động cơ Yahboom](https://www.yahboom.net/study/MD520/14105/)

Bản chỉnh khởi động đã thử trên xe ngày 04/12/2026. Bốn bánh quay riêng hai chiều ở PWM 18% khi kê cao. Với bản chỉnh cuối, sáu nhịp ngắn tiến, lùi, ngang trái/phải và xoay trái/phải trên sàn đều có xung đúng chiều, dừng ổn định và mặt nạ lỗi bằng 0. Quãng đường từ odometry trong các nhịp tịnh tiến khoảng 4,3–6,2 cm; hai nhịp xoay khoảng +13,6° và −12,8°. Đây là số đo từ encoder, cần đối chiếu mốc thực tế để xác nhận độ chính xác và thử thêm khi đi dài hơn trước khi tự lái.

## Biên dịch trên Ubuntu

Nếu Pi đã cài bộ tự phục hồi kết nối Lyo, trước khi dừng Agent để đọc/ghi flash phải tạo `/run/lyo-maintenance` và dừng `lyo-network-ready.timer` cùng service. Nếu bỏ qua, bộ phục hồi có thể mở lại Agent và chiếm cổng serial. Khi bảo trì xong, bỏ cờ và bật lại timer theo [hướng dẫn bảo trì kết nối](../../deploy/time-sync/README.md#bảo-trì-firmware-hoặc-chủ-động-dừng-container). Biên dịch trên Ubuntu không cần dừng các dịch vụ Pi.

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

Bài thử tải tạm thời cho M2 bao gồm khựng 400 ms rồi có xung trở lại ở 5 cm/s, kẹt kéo dài, nhiễu một xung qua lại, dừng trong lúc đang chờ xung và giữ ngưỡng dừng cũ ở 15 cm/s. Đây là kiểm tra logic với xung mô phỏng, chưa xác nhận khả năng vượt gờ thật. Bản chỉnh ngày 06/12/2026 đã biên dịch, **chưa nạp lên bo**.

Biên dịch và mô phỏng xác nhận logic phần mềm. UART, cổng động cơ, cảm biến, hệ số và khả năng dừng vẫn cần đo trên bo và xe thật trước khi sử dụng firmware này.
