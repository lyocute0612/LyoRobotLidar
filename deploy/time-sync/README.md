# Đồng bộ giờ và kết nối tự động Lyo

Ubuntu là mốc giờ cho toàn bộ robot. Dịch vụ `lyo-clock` chỉ đọc và phát giờ hệ thống Ubuntu bằng Chrony `-x`, cổng UDP **1123**; nó không sửa đồng hồ Ubuntu và không cạnh tranh với dịch vụ NTP sẵn có. Pi dùng Chrony để theo Ubuntu qua tên `.local`, mạng Lyo-Demo hoặc LAN trực tiếp. Không cần Internet giữa hai máy; độ đúng của giờ UTC phụ thuộc đồng hồ Ubuntu.

Nguồn và tham số: [Chronyd](https://chrony-project.org/doc/4.2/chronyd.html), [local / server / makestep](https://chrony-project.org/doc/4.2/chrony.conf.html), [Chronyc](https://chrony-project.org/doc/4.2/chronyc.html).

## Cài trên Ubuntu

Chạy bằng tài khoản desktop bình thường, từ thư mục project:

```bash
bash deploy/time-sync/install-ubuntu.sh
```

Installer dùng bản `chronyd` có sẵn hoặc tải gói Chrony từ kho Ubuntu bằng APT và giải nén vào thư mục người dùng; không cần sudo và không thay dịch vụ NTP của Ubuntu. Dịch vụ tự mở khi đăng nhập desktop. Lyo cũng tự khởi động lại dịch vụ đã cài nếu cần.

Mặc định chỉ cho các mạng `192.168.1.0/24`, `10.42.51.0/24`, `192.168.77.0/24` và localhost đọc giờ. Không mở cổng điều khiển Chrony ra mạng. Nếu dùng LAN khác, truyền danh sách mạng riêng cần dùng, ví dụ:

```bash
bash deploy/time-sync/install-ubuntu.sh --allow 192.168.10.0/24 --allow 10.42.51.0/24 --allow 192.168.77.0/24
```

Nếu bật tường lửa Ubuntu, cho phép UDP 1123 từ đúng mạng của Pi. Không cần mở cổng trên router Internet.

## Cài trên Pi

Chép project lên Pi trước. Lấy tên Ubuntu bằng `hostname` trên Ubuntu, thêm `.local`, rồi chạy trên Pi:

```bash
sudo bash deploy/time-sync/install-pi.sh TEN_MAY_UBUNTU.local
```

Installer sao lưu cấu hình cũ trong `/var/backups/lyo-time-*`, cài Chrony thay cho systemd-timesyncd và chỉ dùng Ubuntu làm nguồn giờ. Tên `.local` theo được DHCP; hai địa chỉ dự phòng là `10.42.51.1` và `192.168.77.1`. Không lưu mật khẩu SSH hay mật khẩu Wi-Fi trong project.

Dịch vụ `lyo-network-ready` và bộ hẹn giờ của systemd trên Pi:

- Khi địa chỉ LAN/Wi-Fi thay đổi: đợi mạng ổn định rồi khởi động lại các container `microros-pi`, `ydlidar-s2`, `x3-astra` đã cài để DDS nhận địa chỉ mới.
- Khi địa chỉ giữ nguyên: không khởi động lại container khỏe; thử mở lại container chưa chạy sau mỗi 15 giây nếu thiết bị đã có.
- Thiếu USB của một cảm biến không làm Agent/cảm biến khác bị khởi động lại liên tục.
- Không phát `/cmd_vel`. Sau mất kết nối, quyền lái vẫn cần người dùng bật lại trong Lyo.

Không tự động chuyển Ubuntu sang hotspot vì việc đó có thể ngắt Wi-Fi/Internet đang dùng. Ở nhà, hai máy dùng chung Wi-Fi. Khi trình diễn, bật **Lyo-Demo** trong Lyo trước rồi bật Pi để Pi chọn đúng mạng riêng đã lưu. Khi các máy đã vào cùng mạng, Lyo tiếp tục chờ và tự kết nối nếu Pi/cảm biến lên muộn.

## Khi dùng Lyo

Mở Lyo là tự tìm Pi, nhận odometry và mở đầu nối bo. Không cần bấm **Kết nối Pi 5** khi các nguồn đã sẵn sàng. Nút này vẫn dùng để xem trạng thái hoặc nối lại sau **Dừng tất cả**.

Lyo hiển thị riêng tình trạng chờ bo, chờ đồng bộ giờ hoặc trùng đầu phát lệnh. Không nới giới hạn tuổi dữ liệu, không sửa timestamp cảm biến thành thời điểm nhận, không tự mở khóa lái. Khởi động lại mạng/bo không khôi phục lệnh lái cũ.

## Kiểm tra

```bash
# Ubuntu: giờ được phát phải gần chính giờ hệ thống đang dùng cho ROS
PYTHONPATH="$PWD:$PYTHONPATH" python3 -m lyo_robot.time_sync check 127.0.0.1
systemctl --user status lyo-clock

# Pi
sudo chronyc tracking
sudo chronyc -n sources -v
systemctl status lyo-network-ready.timer
```

Pi cần có nguồn được chọn (`^*`) là Ubuntu. Hai nguồn dự phòng không cùng mạng có thể hiện `^?`; điều đó bình thường.

## Bảo trì firmware hoặc chủ động dừng container

Trên Pi, tạo cờ bảo trì trước khi dừng Agent/nạp firmware để bộ tự phục hồi không mở lại cổng serial trong lúc bảo trì:

```bash
sudo touch /run/lyo-maintenance
sudo systemctl stop lyo-network-ready.timer lyo-network-ready.service
# Tiến hành bảo trì theo hướng dẫn firmware.
# Sau khi kết thúc:
sudo rm -f /run/lyo-maintenance
sudo systemctl start lyo-network-ready.timer
```

Cờ trong `/run` tự mất khi Pi khởi động lại. Bộ hẹn giờ này là dịch vụ hệ điều hành trên Pi, không phải lịch tác vụ trong Codex và không phụ thuộc việc mở chat.

## Gỡ bỏ / khôi phục

Ubuntu: `systemctl --user disable --now lyo-clock.service`.

Pi: gỡ `/etc/NetworkManager/dispatcher.d/90-lyo-network`, rồi tắt cả `lyo-network-ready.timer` và `lyo-network-ready.service`. Khôi phục cấu hình Chrony đã sao lưu, hoặc cài lại systemd-timesyncd nếu muốn quay về cơ chế cũ. Không để hai trình đồng bộ cùng điều chỉnh đồng hồ Pi.
