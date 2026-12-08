# LyoRobotLidar

Ứng dụng Ubuntu để xem cảm biến, lập bản đồ và thử điều hướng cho ROSMASTER X3. Raspberry Pi 5 đọc YDLIDAR S2 và Orbbec Astra Pro. Máy Ubuntu chạy giao diện Lyo, SLAM 2D, RTAB-Map 3D, AMCL, Nav2 và nhận diện AI.

Xe thật mặc định dùng bo MicroROS ESP32-S3 để điều khiển bốn bánh và lấy odometry từ encoder. Các nhịp lái tay sáu hướng đã được thử trên sàn; AMCL và tính đường đã được kiểm tra tại chỗ. Nav2 tự đi tới đích và qua nhiều điểm đã thử trong phòng giả lập, còn việc xác nhận trên xe thật cần thực hiện riêng. RF2O là lựa chọn dự phòng khi chỉ dùng LiDAR.

| Máy | Môi trường | Công việc |
| --- | --- | --- |
| Ubuntu | Ubuntu 22.04 LTS, ROS 2 Humble, Python 3.10 | Giao diện GTK, bản đồ, điều hướng thử và AI |
| Raspberry Pi 5 | Hệ điều hành 64-bit và container ROS 2 Humble trên Ubuntu 22.04 ARM64 | Driver LiDAR, driver camera và cầu RGB-D |

Hai máy cần ở cùng mạng LAN. Các ví dụ dùng `ROS_DOMAIN_ID=20` cho cảm biến và `85` cho Nav2 thử. Khi chép mã nguồn sang máy khác, giữ `rosmaster_x3.py` và thư mục `lyo_robot/` cạnh nhau.

## 1. Cài trên Ubuntu

Mở Terminal ở thư mục chứa tệp `rosmaster_x3.py`. Cài ROS 2 Humble bằng gói `ros-humble-desktop`. Nếu đã có Humble, cài các gói bổ sung bên dưới. [Hướng dẫn ROS 2 Humble cho Ubuntu 22.04](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)

```bash
export LYO_ROOT="$(pwd -P)"
export LYO_WORK="$LYO_ROOT/work"
test -f "$LYO_ROOT/rosmaster_x3.py"
mkdir -p "$LYO_WORK/rf2o_ws/src"

sudo apt update
sudo apt install git curl cmake pkg-config build-essential iputils-ping \
  python3-colcon-common-extensions python3-venv python3-yaml \
  python3-numpy python3-opencv python3-gi python3-gi-cairo gir1.2-gtk-3.0 \
  libboost-dev libeigen3-dev libopencv-dev libpcl-dev \
  ros-humble-eigen3-cmake-module ros-humble-tf2-geometry-msgs \
  ros-humble-slam-toolbox ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-rtabmap-ros ros-humble-image-transport-plugins \
  ros-humble-sensor-msgs-py ros-humble-cv-bridge ros-humble-message-filters \
  ros-humble-robot-state-publisher
```

Biên dịch RF2O để tạo `/odom` từ LiDAR. [Mã nguồn RF2O cho ROS 2](https://github.com/MAPIRlab/rf2o_laser_odometry/tree/ros2)

```bash
source /opt/ros/humble/setup.bash
git clone --branch ros2 --depth 1 https://github.com/MAPIRlab/rf2o_laser_odometry.git \
  "$LYO_WORK/rf2o_ws/src/rf2o_laser_odometry"
cd "$LYO_WORK/rf2o_ws"
colcon build --packages-select rf2o_laser_odometry --cmake-args -DCMAKE_BUILD_TYPE=Release
cd "$LYO_ROOT"
```

Tạo tệp môi trường mà Lyo sẽ tự nạp khi mở. Nếu đã có `x3-env.sh` cho bản cài đặt của bạn, đoạn lệnh giữ tệp đó.

```bash
if [ ! -e "$LYO_WORK/x3-env.sh" ]; then
  cat > "$LYO_WORK/x3-env.sh" <<'BASH'
lyo_work="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$lyo_work/rf2o_ws/install/local_setup.bash"
export ROS_DOMAIN_ID=20 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
BASH
fi
source "$LYO_WORK/x3-env.sh"
ros2 pkg prefix rf2o_laser_odometry
ros2 pkg prefix slam_toolbox
ros2 pkg prefix rtabmap_launch
```

### Cài nhận diện và hỏi đáp trên máy

Bạn có thể bỏ qua nhóm AI nếu chỉ cần camera và bản đồ. Lyo dùng hai môi trường Python riêng để giữ đúng phiên bản OpenCV cho từng nhóm.

```bash
mkdir -p "$LYO_WORK/x3-vision/models" "$LYO_WORK/x3-ai"
python3 -m venv --system-site-packages "$LYO_WORK/x3-vision/advanced-venv"
python3 -m venv --system-site-packages "$LYO_WORK/x3-ai/venv"

"$LYO_WORK/x3-vision/advanced-venv/bin/python" -m pip install \
  'numpy<2' 'opencv-contrib-python==4.11.0.86' 'mediapipe==0.10.32'

"$LYO_WORK/x3-ai/venv/bin/python" -m pip install \
  --index-url https://download.pytorch.org/whl/cpu torch==2.14.1 torchvision==0.29.2
"$LYO_WORK/x3-ai/venv/bin/python" -m pip install \
  'numpy<2' 'opencv-python==4.11.0.86' 'ultralytics==8.4.224'

for model in hand_landmarker face_landmarker pose_landmarker_lite; do
  task="${model%_lite}"
  curl -fL "https://storage.googleapis.com/mediapipe-models/$task/$model/float16/1/$model.task" \
    -o "$LYO_WORK/x3-vision/models/$model.task"
done
curl -fL https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt \
  -o "$LYO_WORK/x3-ai/yolo11n.pt"
```

Nhóm **Hỏi đáp trên máy** cần llama.cpp và mô hình Qwen2.5-1.5B-Instruct GGUF khoảng 1,1 GB. Máy chủ chạy trên Ubuntu tại `127.0.0.1:8080`. [llama.cpp](https://github.com/ggml-org/llama.cpp/tree/b6500), [mô hình Qwen](https://huggingface.co/Qwen/Qwen2.5-1.5B-Instruct-GGUF)

```bash
mkdir -p "$LYO_WORK/x3-llm"
git clone --depth 1 --branch b6500 https://github.com/ggml-org/llama.cpp.git \
  "$LYO_WORK/x3-llm/runtime"
cmake -S "$LYO_WORK/x3-llm/runtime" -B "$LYO_WORK/x3-llm/runtime/build" \
  -DCMAKE_BUILD_TYPE=Release -DLLAMA_CURL=OFF
cmake --build "$LYO_WORK/x3-llm/runtime/build" --target llama-server --parallel 4
curl -fL --retry 2 \
  https://huggingface.co/Qwen/Qwen2.5-1.5B-Instruct-GGUF/resolve/main/qwen2.5-1.5b-instruct-q4_k_m.gguf \
  -o "$LYO_WORK/x3-llm/qwen2.5-1.5b-instruct-q4_k_m.gguf"
```

## 2. Chuẩn bị Raspberry Pi 5

### Pi đã có hai container cảm biến

Kiểm tra trạng thái trên Pi. Nếu một trong hai container của bản cài đặt này đang dừng, khởi động container đó.

```bash
sudo docker ps -a --format '{{.Names}}  {{.Status}}'
# Nếu đang dừng
sudo docker start ydlidar-s2
sudo docker start x3-astra
```

Khi cả hai chạy, sang phần mở Lyo trên Ubuntu. Mỗi cảm biến chỉ cần một driver đang chạy.

### Pi cài mới bằng Docker

Cài Docker trên hệ điều hành 64-bit của Pi. Chép thư mục dự án lên Pi và mở terminal trong thư mục đó. Cắm LiDAR và Orbbec trước khi tạo container. Liệt kê cổng nối tiếp và chọn đúng cổng của YDLIDAR S2, nhất là khi có cả bo X3 cắm USB. [Hướng dẫn cài Docker Engine](https://docs.docker.com/engine/install/)

```bash
export LYO_ROOT="$(pwd -P)"
uname -m
ls -l /dev/serial/by-id/ /dev/serial/by-path/
```

Thay `/dev/serial/by-id/DUONG_DAN_LIDAR` bằng cổng vừa tìm được. Nếu hệ thống chỉ có đường dẫn theo cổng vật lý, dùng đường dẫn trong `/dev/serial/by-path/`. Container cần truy cập cổng LiDAR và thiết bị USB của Orbbec. [Image ROS Humble ARM64](https://hub.docker.com/_/ros), [quyền thiết bị của Docker](https://docs.docker.com/reference/cli/docker/container/run/#device-cgroup-rule)

```bash
LIDAR_DEVICE=/dev/serial/by-id/DUONG_DAN_LIDAR
test -c "$LIDAR_DEVICE" && sudo docker run -it --name lyo-sensors --network host \
  --device "$LIDAR_DEVICE:/dev/lidar" \
  --mount type=bind,src=/dev/bus/usb,dst=/dev/bus/usb \
  --device-cgroup-rule 'c 189:* rw' \
  --mount "type=bind,src=$LYO_ROOT,dst=/lyo,readonly" \
  ros:humble-ros-base-jammy bash
```

Biên dịch YDLidar-SDK, driver YDLIDAR nhánh Humble và driver Astra Pro trong container. Driver Orbbec ở bản này kèm OpenNI2 cho ARM64. Lệnh dưới giới hạn số tác vụ biên dịch để Pi dùng ít bộ nhớ hơn. [YDLidar-SDK](https://github.com/YDLIDAR/YDLidar-SDK/tree/V1.2.7), [driver YDLIDAR](https://github.com/YDLIDAR/ydlidar_ros2_driver/tree/humble), [driver Orbbec](https://github.com/orbbec/ros2_astra_camera/tree/f7e71d9ce806e788cb48d8580aac2c778fba4214)

```bash
apt-get update
apt-get install -y git cmake pkg-config build-essential python3-colcon-common-extensions \
  python3-yaml python3-numpy python3-opencv usbutils \
  libopencv-dev libeigen3-dev libgflags-dev libgoogle-glog-dev libusb-1.0-0-dev libuvc-dev \
  ros-humble-cv-bridge ros-humble-message-filters ros-humble-image-geometry \
  ros-humble-image-transport ros-humble-image-publisher ros-humble-camera-info-manager \
  ros-humble-tf2-eigen ros-humble-tf2-sensor-msgs ros-humble-visualization-msgs

git clone --depth 1 --branch V1.2.7 https://github.com/YDLIDAR/YDLidar-SDK.git /root/YDLidar-SDK
cmake -S /root/YDLidar-SDK -B /root/YDLidar-SDK/build \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF
cmake --build /root/YDLidar-SDK/build --parallel 2
cmake --install /root/YDLidar-SDK/build
ldconfig

mkdir -p /root/lyo-sensors-ws/src
cd /root/lyo-sensors-ws
git clone --depth 1 --branch humble https://github.com/YDLIDAR/ydlidar_ros2_driver.git src/ydlidar_ros2_driver
git clone https://github.com/orbbec/ros2_astra_camera.git src/ros2_astra_camera
git -C src/ros2_astra_camera checkout f7e71d9ce806e788cb48d8580aac2c778fba4214
sed -i '/^set(CMAKE_BUILD_TYPE "Debug")$/d' src/ros2_astra_camera/astra_camera/CMakeLists.txt
source /opt/ros/humble/setup.bash
export CMAKE_PREFIX_PATH="/usr/local${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LIBRARY_PATH="/usr/local/lib${LIBRARY_PATH:+:$LIBRARY_PATH}"
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --parallel-workers 1 \
  --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
```

Chạy LiDAR và camera trong **hai phiên terminal của cùng container**. Với một terminal mới trên Pi, dùng `sudo docker exec -it lyo-sensors bash` để vào container. Sau khi Pi khởi động lại, dùng `sudo docker start lyo-sensors` trước khi mở các terminal và chạy lại hai lệnh cảm biến. Nếu cổng USB thay đổi sau khi rút cắm, kiểm tra lại thiết bị đã gán vào container.

```bash
# Terminal LiDAR, bên trong container
source /opt/ros/humble/setup.bash
source /root/lyo-sensors-ws/install/local_setup.bash
python3 /lyo/rosmaster_x3.py --domain 20 --udp-only lidar --port /dev/lidar
```

```bash
# Terminal camera, bên trong container
source /opt/ros/humble/setup.bash
source /root/lyo-sensors-ws/install/local_setup.bash
python3 /lyo/rosmaster_x3.py --domain 20 --udp-only camera
```

Lệnh `camera` khởi động Astra Pro và cầu ảnh RGB-D. Nếu Astra đã chạy riêng và phát đúng `/camera/color/image_raw`, `/camera/depth/image_raw` và `/camera/color/camera_info`, hãy dùng lệnh `bridge` trong cùng miền ROS để nén và đồng bộ ảnh.

Từ Ubuntu, xác nhận thấy `/scan`, `/x3/rgbd/color/compressed` và `/x3/rgbd/depth/compressedDepth`. `/odom` xuất hiện sau khi RF2O chạy trên Ubuntu. Luồng xem nhanh có ảnh khi Lyo hoặc một trình xem đăng ký nhận. Nhấn `Ctrl+C` để kết thúc lệnh đo tần số quét.

```bash
cd "$LYO_ROOT"
source "$LYO_WORK/x3-env.sh"
python3 rosmaster_x3.py --domain 20 --udp-only status
ros2 topic hz /scan
```

Bài thử phần cứng dùng Pi 5 với hai container cảm biến đã chuẩn bị. Công thức dựng một container từ image sạch ở trên dùng cùng các driver và cấu hình cảm biến, chưa được chạy lại trọn vẹn trên một Pi mới.

## 3. Mở Lyo trên Ubuntu

Từ thư mục dự án, chạy `python3 rosmaster_x3.py app --work-dir "$LYO_WORK"`. Khi mở terminal mới, đặt lại `LYO_ROOT` và `LYO_WORK` như ở mục 1. Trên máy đã cài biểu tượng **LyoRobotLidar**, có thể mở bằng biểu tượng đó.

Lyo mặc định dùng odometry và bảng lái của bo MicroROS ESP32-S3 cho xe thật. Khi mở app, Lyo tự tìm Pi và mở đầu nối điều khiển sau khi có dữ liệu hợp lệ; Pi lên muộn thì app tiếp tục chờ và thử lại. Nút **Kết nối Pi 5** dùng để xem tình trạng mạng/giờ/cảm biến hoặc nối lại sau **Dừng tất cả**. Khi **Lái MicroROS** sẵn sàng, người dùng mới bấm **Cho phép lái bo MicroROS** để lái. Tự kết nối không tự chạy xe. Đầu nối do app mở được đóng khi dừng tất cả hoặc đóng Lyo. Để dùng Lyo chỉ với LiDAR, mở app với `--odom-source rf2o`.

Để đồng bộ giờ tự động cả khi không có Internet, cài nguồn giờ người dùng trên Ubuntu và Chrony client trên Pi theo [hướng dẫn đồng bộ giờ và kết nối tự động](deploy/time-sync/README.md). Trên cặp máy đã cài, chỉ cần mở Lyo và bật Pi trong cùng mạng; không cần SSH để sửa giờ mỗi lần.

Để tạo biểu tượng trên Ubuntu, chạy một lần từ thư mục dự án.

```bash
export LYO_ROOT="$(pwd -P)"
export LYO_WORK="$LYO_ROOT/work"
mkdir -p "$HOME/.local/share/applications"
cat > "$HOME/.local/share/applications/org.lyorobot.LyoRobotLidar.desktop" <<DESKTOP
[Desktop Entry]
Type=Application
Name=LyoRobotLidar
Exec=/usr/bin/python3 "$LYO_ROOT/rosmaster_x3.py" app --work-dir "$LYO_WORK"
Terminal=false
Icon=camera-web
Categories=Science;
DESKTOP
```

Tìm **LyoRobotLidar** trong danh sách ứng dụng. Thanh bên trái có **Camera**, **Bản đồ**, **Nhận diện** và **Điều hướng**. Ở giữa là khung xem, bên phải là các nút thao tác và chi tiết của chế độ đang mở. Trạng thái LiDAR và Orbbec nằm ở đầu cửa sổ. **Nhật ký** và **Dừng tất cả** nằm cuối thanh bên. Nếu một tiến trình lỗi, Lyo dọn các tiến trình trong nhóm, báo thành phần lỗi và hiện **Thử lại**. Chọn **Hỏi Lyo** trên thanh bên để mở bảng hỏi đáp và nhấn **Esc** để quay lại các nút thao tác.

## 4. Chạy từng chức năng trong Lyo

| Chức năng | Cách dùng |
| --- | --- |
| Camera Orbbec | Chọn **Camera**. Dùng **+**, **−** hoặc con lăn để zoom, **Căn lại** để về khung ban đầu. Chi tiết tốc độ cảm biến, gửi, nhận và hiển thị nằm bên phải. |
| Camera và lái xe | Từ **Camera**, bấm **Lái xe với camera**; hoặc vào **Điều hướng → Camera + lái**. Ảnh trực tiếp ở giữa, tốc độ, nút hướng, nút dừng và encoder M1–M4 ở bên phải. Kết nối Pi rồi bấm **Cho phép lái bo MicroROS**; giữ hướng để chạy, nhả để dừng. Mặc định dừng và khóa lái nếu mất ảnh mới quá 0,8 giây. Khi hình trở lại phải bật lái lại. Có thể bỏ chọn **Dừng khi mất hình camera** để thử xe bằng quan sát trực tiếp. |
| SLAM 2D | Chọn **Bản đồ → 2D → Bắt đầu quét**. Di chuyển xe bằng tay chậm để LiDAR quan sát các vùng mới. Điểm cam là dữ liệu quét trực tiếp. Khi đã có bản đồ, nút chính đổi thành **Dừng và lưu**. Thước ở góc dưới bên trái cập nhật theo mức phóng to bản đồ. |
| Lưu và mở bản đồ 2D | **Lưu bản đồ 2D** trong bảng bên phải lưu `.yaml`, `.png`, `.posegraph` và `.data` cùng tên. Sau khi lưu thành công, bấm **Tính đường với bản đồ này**: Lyo kết thúc phiên quét, chuyển sang Tính đường và tự mở AMCL/Nav2 với bản đồ vừa lưu. Không phải chọn lại tệp. Nút này cũng có sau **Dừng và lưu**, hoặc khi mở bản đồ trong **Bản đồ → Đã lưu**. Xe chưa chạy; tiếp theo đặt vị trí AMCL rồi chọn điểm đầu và đích. |
| Quét mới hoặc quét tiếp | Chọn **Quét bản đồ mới** khi phiên trực tiếp sẵn sàng hoặc chọn **Quét tiếp từ tệp**. Nếu quét tiếp, chọn bản đồ có dữ liệu SLAM đi kèm, rồi nhấn tại vị trí hiện tại của xe và kéo theo hướng đầu xe. Lyo tự lưu phiên hiện tại trước khi chuyển. |
| Mở lại phiên quét gần nhất | Lyo tự lưu phiên 2D đã nhận bản đồ khi dừng quét, dừng tất cả hoặc đóng app. Bấm **Mở phiên quét gần nhất** để xem bản đồ đã tự lưu, rồi kéo từ vị trí hiện tại của xe theo hướng đầu xe để quét tiếp. Nếu tự lưu thất bại, app cho giữ phiên đang chạy để thử lưu lại. |
| Bản đồ 3D | Chọn **Bản đồ → 3D → Quét 3D** để quét tiếp vào `work/x3-control/maps/lyo-3d.db`. Kéo để xoay, cuộn để zoom. Muốn mở bản đồ khác, dừng 3D rồi bấm **Định vị trên bản đồ đã lưu** và chọn tệp `.db`. Lyo mở bản sao tạm để giữ nguyên tệp gốc. |
| AMCL | Vào **Điều hướng → Tính đường**, bấm **Chọn bản đồ Nav2**, chọn `.yaml`, rồi bấm **Chạy Nav2**. Lyo tự khởi động scan và odometry nếu cần. Nếu Nav2 đang chạy, dừng và chạy lại để nạp bản đồ mới chọn. Bấm **Đặt vị trí AMCL**, nhấn vị trí thật của xe, kéo theo hướng đầu xe và thả. |
| Nav2 | Chờ nhóm báo **Sẵn sàng tính đường**. Trong **Tính đường**, bấm ô trống làm điểm đầu, sau đó bấm ô đích để xem đường tính được. Nếu bộ lập đường chưa hoạt động sau 30 giây, Lyo dừng nhóm để bạn có thể bấm **Thử lại**. |
| Bám vạch, màu và QR | Trong **Nhận diện**, chọn **Nhận diện vạch**, **Theo dõi màu** hoặc **Đọc mã QR**. Lyo chỉ chạy chế độ được chọn. Trong **Nhận diện vạch**, bấm **Chọn màu vạch** và kéo một vùng nằm bên trong vạch. Lyo lưu màu cho lần mở sau. Bấm **Dùng màu mặc định** để quay về vạch vàng. |
| KCF | Chọn **Theo dõi KCF** rồi kéo một khung bao quanh vật thể trên ảnh. Kéo lại nếu mất mục tiêu. |
| MediaPipe và YOLO | Chọn **Bàn tay**, **Khuôn mặt**, **Tư thế** hoặc **Vật thể YOLO** trong nhóm nhận diện. |
| LLM | Mở **Hỏi Lyo**, bấm **Bật Hỏi Lyo** rồi nhập câu hỏi và bấm **Gửi câu hỏi**. Ví dụ “LiDAR đo gần nhất bao nhiêu ở phía trước?” |
| Tốc độ lái tay | Bảng **Camera + lái** có ba mức tiến/lùi **5, 15, 25 cm/s**. Đi ngang tối đa **12 cm/s**, xoay giữ giới hạn riêng. Đổi mức tốc độ sẽ nhả hướng đang giữ; nhấn hướng lại để chạy. Nav2 và các chế độ tự lái giữ giới hạn thấp riêng. Bo STM32 cũ vẫn giới hạn 12 cm/s. Nếu đang dùng đầu nối mở từ terminal trước bản cập nhật, cần dừng và mở lại đầu nối đó để nhận giới hạn mới. |

Bản đồ mẫu `x3-slam-test.yaml` và `.png` dùng để mở và thử giao diện Nav2. Hãy lập bản đồ tại chỗ để thử AMCL trong phòng của bạn.

### Màu và độ chi tiết của bản đồ 3D

Nhóm **Quét 3D** tự mở `rtabmap_util/map_assembler` trên Ubuntu để dựng lớp hiển thị `/x3_rgbd/cloud_rgb` từ dữ liệu RGB-D và đồ thị vị trí đã tối ưu. Lớp này dựng lại các ô cục bộ ở 2 cm, lấy depth cách 2 pixel, phạm vi 0,15–4 m; không đổi lưới điều hướng và không ghi đè bản đồ cũ. Đây là chức năng của [RTAB-Map map_assembler](https://github.com/introlab/rtabmap_ros/blob/ros2/rtabmap_util/doc/map_assembler.md).

Trình xem giữ màu RGB camera, lấy tối đa 120.000 điểm để vẽ, xử lý che khuất và lưu khung vẽ để tránh vẽ lại khi không thay đổi. Lớp ô thưa `/x3_rgbd/cloud_map` vẫn dùng dự phòng và tương thích ORB-SLAM2. Dòng trạng thái phân biệt nguồn có RGB và nguồn không có màu.

Đây vẫn là đám mây điểm có màu, chưa phải lưới bề mặt phủ ảnh. Độ đầy đủ phụ thuộc ảnh depth hợp lệ, ánh sáng, chuyển động camera và chất lượng theo dõi lúc quét. Mở một bản đồ cũ thiếu dữ liệu không tái tạo được những vùng camera chưa ghi.

Nav2 với odometry MicroROS dùng đường bao xe dài **24 cm**, rộng **27 cm** cho cả hai bản đồ chi phí. Đường bao tạm đặt đối xứng quanh `base_footprint` (tâm hình chữ nhật bốn bánh). Trước lần tự lái đầu tiên, đối chiếu khoảng nhô ra trước, sau, trái và phải tính từ tâm này. Nếu xe lệch tâm, cập nhật các tọa độ `MICROROS_FOOTPRINT` trong `lyo_robot/navigation.py` theo các số đo riêng.

## 5. Lệnh riêng trên Ubuntu

Để chạy thủ công, dừng nhóm tương ứng trong Lyo trước. Mỗi dòng khởi động một tiến trình có thể chạy trong terminal riêng. Bắt đầu mỗi terminal từ thư mục dự án rồi nạp môi trường như sau.

```bash
export LYO_ROOT="$(pwd -P)"
export LYO_WORK="$LYO_ROOT/work"
source "$LYO_WORK/x3-env.sh"
```

### LiDAR, SLAM và bản đồ 3D

Mở các tiến trình theo thứ tự từ trên xuống. Với bản đồ trực tiếp, hai lệnh đầu tạo scan chuẩn hóa và odometry, sau đó chạy SLAM 2D. RTAB-Map dùng luồng RGB-D do `rgbd-local` giải mã.

```bash
python3 rosmaster_x3.py --udp-only scan-stable
python3 rosmaster_x3.py --udp-only odometry --scan-topic /x3/scan/stable
python3 rosmaster_x3.py --udp-only slam --scan-topic /x3/scan/stable
python3 rosmaster_x3.py --udp-only rgbd-local
python3 rosmaster_x3.py --udp-only rtabmap --orb --raw-rgbd --database "$LYO_WORK/test-3d.db"
```

Trong terminal xử lý bản đồ, lưu hoặc tạo bản sao khi SLAM đang chạy.

```bash
python3 rosmaster_x3.py --udp-only save-scan "$LYO_WORK/maps/phong"
python3 rosmaster_x3.py --udp-only archive-map "$LYO_WORK/maps/luu-tru"
```

Để quét tiếp từ bản đồ `phong`, dừng tiến trình SLAM cũ. Thay ba số sau `--start-pose` bằng tọa độ X, Y tính theo mét và góc hướng đầu xe tính theo radian trên bản đồ đã lưu. Đưa vào tên gốc của cặp tệp `.posegraph` và `.data`. Bản sao tự động trong thư mục lưu trữ dùng tên gốc `slam` cạnh `map.yaml`.

```bash
python3 rosmaster_x3.py --udp-only slam --scan-topic /x3/scan/stable \
  --posegraph "$LYO_WORK/maps/phong" --start-pose 0.0 0.0 0.0
```

### AMCL và Nav2

Giữ `scan-stable` và `odometry` đang chạy trên miền 20. Dùng terminal riêng cho cầu chuyển dữ liệu. Chọn `amcl` nếu chỉ cần định vị, hoặc `nav2` nếu muốn tính đường cùng AMCL. Thay ba số ví dụ sau `--initial-pose` bằng vị trí X, Y và hướng thật của xe trên bản đồ. X và Y tính theo mét, góc tính theo radian.

```bash
python3 rosmaster_x3.py --domain 20 --udp-only nav-relay 85

# Chọn một trong hai lệnh sau, ở terminal khác
python3 rosmaster_x3.py --domain 85 --udp-only amcl "$LYO_WORK/maps/phong.yaml" --initial-pose 0.0 0.0 0.0
python3 rosmaster_x3.py --domain 85 --udp-only nav2 "$LYO_WORK/maps/phong.yaml" --initial-pose 0.0 0.0 0.0
```

Các nút hướng trong chế độ xem tín hiệu phát `/x3/teleop/joy_cmd_vel` ở miền điều hướng riêng. Dùng cửa sổ **Giả lập** để xe ảo chạy tới đích theo Nav2.

### Nhận diện và LLM

```bash
VISION_PY="$LYO_WORK/x3-vision/advanced-venv/bin/python"
MODELS="$LYO_WORK/x3-vision/models"

"$VISION_PY" rosmaster_x3.py --udp-only line --preset yellow
"$VISION_PY" rosmaster_x3.py --udp-only color --preset red
"$VISION_PY" rosmaster_x3.py --udp-only qr
"$VISION_PY" rosmaster_x3.py --udp-only kcf --bbox 112 66 72 84
"$VISION_PY" rosmaster_x3.py --udp-only hands --model "$MODELS/hand_landmarker.task"
"$VISION_PY" rosmaster_x3.py --udp-only face --model "$MODELS/face_landmarker.task"
"$VISION_PY" rosmaster_x3.py --udp-only pose --model "$MODELS/pose_landmarker_lite.task"
"$LYO_WORK/x3-ai/venv/bin/python" rosmaster_x3.py --udp-only yolo \
  --model "$LYO_WORK/x3-ai/yolo11n.pt" --device cpu
```

Các lệnh từ `line` đến `pose` nhận thêm `--image-file` để thử trên ảnh có sẵn. Có thể thêm `--output` để lưu ảnh đã đánh dấu. Với KCF, đổi bốn số sau `--bbox` thành tọa độ góc trên trái, chiều rộng và chiều cao của vật thể theo pixel.

```bash
# Terminal máy chủ LLM
python3 rosmaster_x3.py llm-serve \
  --binary "$LYO_WORK/x3-llm/runtime/build/bin/llama-server" \
  --weights "$LYO_WORK/x3-llm/qwen2.5-1.5b-instruct-q4_k_m.gguf"

# Terminal gửi câu hỏi
python3 rosmaster_x3.py --udp-only llm "LiDAR đo được gì phía trước?"
```

## 6. Kiểm tra lỗi thường gặp

- **Ubuntu không thấy LiDAR hoặc Orbbec.** Kiểm tra hai máy cùng Wi-Fi hoặc LAN, dùng cùng miền ROS 20 và Fast DDS. Trong Docker dùng `--network host`. Kiểm tra `/scan` trên Pi trước khi kiểm tra Ubuntu. Với camera, kiểm tra cả topic màu và độ sâu. Dùng nút **Nhật ký** nếu nhóm trên Ubuntu báo dừng.
- **Có `/scan` nhưng thiếu `/odom`.** Với `LYO_ODOM_SOURCE=microros`, kiểm tra Agent trên Pi và dữ liệu `/odom_raw` từ bo. Với nguồn RF2O, kiểm tra gói bằng `ros2 pkg prefix rf2o_laser_odometry` và kiểm tra `scan-stable` có phát `/x3/scan/stable` hay không.
- **Có dữ liệu cảm biến nhưng Lyo từ chối dùng.** Kiểm tra đồng hồ Pi và Ubuntu bằng `timedatectl status` trên mỗi máy. Đồng bộ giờ trước khi mở Lyo. Bộ nhận yêu cầu dấu thời gian tiến về trước, trễ tối đa 0,75 giây và sớm tối đa 0,25 giây so với Ubuntu. Dữ liệu trễ bị loại để tránh dùng lại dữ liệu cũ trong cảnh giới và điều hướng.
- **Camera báo đang chờ số liệu từ Pi 5.** Dùng cùng phiên bản mã trên Pi và Ubuntu, rồi khởi động lại tiến trình camera trên Pi. Số đo **cảm biến** lấy từ ảnh Orbbec vào cầu RGB-D, **gửi** lấy sau khi nén, **nhận** lấy trên Ubuntu và **hiển thị** đếm hình thực tế Lyo vẽ. Luồng xem nhanh và cặp ảnh RGB-D có tốc độ riêng.
- **Lyo báo mất theo dõi 3D.** Bật thêm đèn hoặc hướng Orbbec về vùng có chi tiết, rồi di chuyển chậm. Lyo vẫn hiển thị đám mây điểm gần nhất. Khi định vị trên bản đồ đã lưu, Lyo báo đã nhận vị trí sau khi RTAB-Map khớp cảnh hiện tại với bản đồ.
- **Mở bản đồ 3D cũ.** Dừng nhóm 3D rồi chọn tệp `.db` từ giao diện. Lyo giữ tệp gốc và chạy định vị bằng bản sao. Với RTAB-Map 0.23.14, Lyo tự biên dịch bản sửa khi khởi động lần đầu. Nếu bước đó lỗi, xem `work/x3-control/jobs/rtabmap.log` và kiểm tra `build-essential`, `pkg-config`, `libopencv-dev` và `libpcl-dev`.
- **Không quét tiếp được bản đồ 2D.** Kiểm tra cặp tệp SLAM `.posegraph` và `.data` nằm bên cạnh cấu hình bản đồ. Bản sao khi chuyển bản đồ nằm ở `work/x3-control/maps/luu-tru/`. Phiên tự lưu khi dừng hoặc đóng app nằm ở `work/x3-control/maps/tu-dong/`.

### Kết nối Pi 5 khi trình diễn ngoài nhà

Trong cửa sổ Lyo thường, bấm **Kết nối Pi 5** để xem phản hồi mạng của Pi, tình trạng LiDAR và Orbbec, cùng nguồn odometry đang phát. RF2O tính odometry trên Ubuntu. Dữ liệu truyền qua ROS 2 trên mạng nội bộ. SSH dùng khi cần quản trị Pi.

Với hai máy đã được ghép hồ sơ **Lyo-Demo**:

1. Mở Lyo và bấm **Kết nối Pi 5 → Bật mạng Lyo-Demo** trên Ubuntu. Wi-Fi hiện tại của Ubuntu sẽ ngắt khi card mạng chuyển sang phát hotspot. Nếu Internet đang đi qua card Wi-Fi đó, Ubuntu sẽ tạm mất Internet. Lyo mở lại để ROS bắt đầu nhận dữ liệu trên mạng mới.
2. Bật Pi. Pi sẽ tự vào mạng Lyo-Demo, với địa chỉ `10.42.51.2`. Ubuntu dùng `10.42.51.1`.
3. Bấm **Kết nối Pi 5** để xem dữ liệu. Nếu Pi đã vào mạng mà đang chờ LiDAR, camera hoặc odometry, chờ vài giây cho các cảm biến khởi động. Khi đổi giữa Lyo-Demo và Wi-Fi nhà, bật xe sau khi Ubuntu đã vào mạng đích để các dịch vụ trên Pi dùng đúng địa chỉ.

Hai máy dùng một mạng riêng và có thể trình diễn cảm biến, bản đồ đã lưu và AI chạy tại chỗ khi không có Internet. Khi cần phương án dự phòng, cắm cáp LAN trực tiếp và dùng IP tĩnh cùng mạng trên hai máy, ví dụ `192.168.77.1/24` và `192.168.77.2/24`, không đặt cổng mặc định trên kết nối LAN trực tiếp. Nút Lyo nhận cặp địa chỉ này. Mỗi máy vẫn có thể tham gia mạng Wi-Fi riêng khi dùng cáp trực tiếp. [Hotspot NetworkManager](https://www.networkmanager.dev/docs/api/latest/nmcli.html) · [Cấu hình mạng Raspberry Pi](https://www.raspberrypi.com/documentation/computers/configuration.html)

Khi chuẩn bị cặp máy khác, tạo điểm phát Wi-Fi có bảo vệ tên `Lyo-Demo` trên Ubuntu với IPv4 chia sẻ và địa chỉ `10.42.51.1/24`. Trên Pi, lưu cùng tên mạng và mật khẩu trong NetworkManager, bật tự kết nối và gán IPv4 tĩnh `10.42.51.2/24`.

Pi chạy container cảm biến ở chế độ mạng máy chủ. Khi bo MicroROS và S2 dùng cùng loại chuyển đổi CP2102, mỗi container cần một liên kết thiết bị theo cổng USB vật lý. Dùng `udevadm info -q property -n /dev/ttyUSB0` hoặc `/dev/ttyUSB1` để lấy `ID_PATH` của bo, sau khi đối chiếu thiết bị nào là bo. Tạo quy tắc udev gán đúng `ID_PATH` đó thành `/dev/x3-microros`. Trong Docker, ánh xạ liên kết này vào `/dev/ttyUSB0` của container `microros-pi`. Nếu đổi cổng USB vật lý, cập nhật quy tắc nhận thiết bị trên Pi.

Dịch vụ trong `deploy/pi5/` đợi thiết bị của bo rồi chạy Agent khi Pi khởi động. Cài script với quyền thực thi vào `/usr/local/libexec/lyo-microros-autostart` và unit vào `/etc/systemd/system/`, sau đó bật unit. Nếu cần khởi động lại Agent khi đang dùng firmware gốc và odometry chưa trở lại, khởi động lại nguồn bo khi xe ở trạng thái dừng.

## 7. Mô phỏng Lyo ngay trên Ubuntu

### Chế độ tự lái và bản đồ 3D bổ sung

- Trong **Điều hướng → Tính đường**, chọn điểm đầu và điểm đích hoặc bật **Chọn nhiều điểm** để đi qua các điểm theo thứ tự. Trên xe thật, chế độ MicroROS cần odometry từ bo, vị trí LiDAR, số xung M1–M4 đang cập nhật và vị trí AMCL do người dùng đặt. Lyo chỉ chuyển lệnh trong phiên tự lái được bật rõ ràng.
- Trong **Nhận diện**, có nút bám vạch và bám mục tiêu màu hoặc KCF. Hai chế độ bám mục tiêu cần độ sâu đã ghép với ảnh màu. Mất mục tiêu sẽ khóa phiên lái. Trong **Đọc mã QR**, có thể tạo ảnh PNG từ nội dung nhập trên máy.
- Trong **Điều khiển thử**, LiDAR có chế độ tránh vật cản, bám cụm điểm gần phía trước và chỉ báo cảnh giới. Cụm điểm không dùng để nhận dạng người. **Dừng** khóa lái. Khi LiDAR thiếu vùng quan sát cần thiết, bộ điều khiển giữ tốc độ bằng 0.
- **Tuần tra theo hình** dùng odometry để đi theo tam giác, hình vuông, hình bình hành hoặc vòng tròn tính từ vị trí hiện tại. Chọn kích thước và tùy chọn **Lặp vòng** trước khi bắt đầu. LiDAR chặn chuyển động theo hướng có vật cản gần.
- Khi đang quét 2D, **Tự khám phá** tìm đường tiếp cận vùng biên chưa quét qua các ô trống đã biết. Chế độ dừng nếu mất định vị, thiếu dữ liệu hoặc không còn biên có thể tiếp cận.
- **Bản đồ → 3D → Quét ORB-SLAM2** dùng ảnh RGB-D đã căn chỉnh. Khi dừng phiên có dữ liệu, Lyo lưu đám mây PCL thành `map.pcd` và cây chiếm chỗ thành `map.bt` trong thư mục phiên. Phiên RTAB-Map tiếp tục dùng các tệp bản đồ riêng.

Để cài bộ ORB-SLAM2 tùy chọn trên Ubuntu với ROS 2 Humble, cần `libopencv-dev`, `libpcl-dev`, `liboctomap-dev`, `libboost-serialization-dev`, `ros-humble-cv-bridge` và `ros-humble-pcl-conversions`. Từ thư mục dự án, nạp môi trường ROS rồi chạy:

```bash
bash deploy/orbslam2/build.sh "$LYO_WORK/lyo-orbslam2"
```

Quá trình cài biên dịch lõi ORB-SLAM2 từ bản nguồn được ghim phiên bản trong thư mục làm việc. [Nguồn ORB-SLAM2](https://github.com/raulmur/ORB_SLAM2) · [Mã nguồn nhánh dùng để biên dịch](https://github.com/pfedom/orb_slam_2_ros2)

Mở Lyo bình thường và bấm **Giả lập** ở đầu cửa sổ. Cửa sổ **LyoRobotLidar · Giả lập** tự tạo phòng ảo, bo MicroROS ảo, LiDAR, odometry và camera RGB-D. Pi, bo và động cơ có thể để rút dây. Mô phỏng dùng miền ROS 169 và Nav2 dùng miền 170 trên máy Ubuntu. Bản đồ và nhật ký giả lập lưu riêng trong `$LYO_WORK/x3-simulation/`.

| Bài thử | Cách dùng |
| --- | --- |
| Lái và encoder | Vào **Điều hướng → Điều khiển thử** để xem số xung tích lũy từng cổng M1–M4. Bật **Bật lái giả lập**, giữ nút hướng rồi nhả để xem số đếm thay đổi. Có thể dừng bằng **Dừng**. Xe ảo bị chặn khi đến sát tường hoặc vật cản. |
| Bo MicroROS | Bấm **Bo MicroROS** để thử nút bo, LED, pin yếu và IMU. **Ngắt agent** dừng động cơ ảo và tạm dừng dữ liệu của bo. **Nối lại agent** khôi phục dữ liệu. Sau khi **Đặt mốc đo**, hãy lái hoặc xoay xe và xem độ dời và góc quay. |
| SLAM 2D | Vào **Bản đồ → 2D → Bắt đầu quét**. Chuyển qua bảng lái để di chuyển xe ảo, sau đó trở lại bản đồ để **Dừng và lưu**. |
| AMCL và Nav2 | Vào **Điều hướng → Tính đường**, chọn **Chạy Nav2** với bản đồ khu phòng ảo mặc định. Chọn điểm đầu và đích để xem đường, rồi bấm **Chạy tới đích giả lập**. Có thể hủy lượt chạy trong cùng màn hình. |
| Camera và nhận diện | Vào **Camera** để xem phòng ảo. Phòng có vạch vàng, mục tiêu đỏ và QR mẫu. Vào **Nhận diện** để chọn chế độ hoặc **Bản đồ → 3D** để thử RTAB-Map. Để thử người, tay, khuôn mặt hoặc vật thể cụ thể, mở mô phỏng với ảnh thử riêng. |
| Hỏi Lyo | Bấm **Hỏi Lyo**, bật mô hình và hỏi về hình ảnh hoặc LiDAR của phòng ảo. |

Mở trực tiếp từ terminal hoặc dùng một ảnh thử riêng cho camera.

```bash
python3 rosmaster_x3.py app --work-dir "$LYO_WORK" --simulate-world
python3 rosmaster_x3.py app --work-dir "$LYO_WORK" --simulate-world --sim-image /path/to/test.jpg
```

Ảnh tùy chọn được lặp lại với độ sâu giả định để thử nhận diện. Hãy dùng phòng ảo mặc định để thử SLAM 3D. Đóng cửa sổ giả lập trước khi mở lại với ảnh khác. Trong mô phỏng, bộ đổi lệnh tay cầm có thể nhận tin nhắn Joy giả theo đúng cấu hình nút giữ. Nút chạy tới đích được cung cấp trong cửa sổ giả lập.

### Giao diện của bo MicroROS

Mô phỏng bám danh sách topic của firmware Yahboom v2.0.0. Động học mecanum, hệ số PID, pin, va chạm, kích thước URDF và bộ ước lượng hướng đều là mô hình thử cho Lyo. Giới hạn quay ngang thực tế cần đo trên bo và cấu hình xe. Mẫu điều khiển xe trong khóa học Yahboom bỏ qua thành phần tốc độ ngang. [Tài liệu Yahboom MicroROS-Board](https://www.yahboom.net/study/MicroROS-Board) · [Firmware và mã mẫu](https://drive.google.com/drive/folders/1Vp9qGsNR_A76mk58JC9xvXpZ0nmrffEy?usp=sharing)

| Loại | Topic | Dữ liệu |
| --- | --- | --- |
| Bo phát | `/odom_raw`, `/imu`, `/scan`, `/battery` | Odometry từ bánh, IMU theo đơn vị trong mã mẫu, LiDAR và điện áp theo 0,1 V |
| Encoder Lyo giả lập | `/wheel_encoder_ports`, `/encoder_fault_ports` | Bốn số đếm có dấu theo M1–M4 và mặt nạ lỗi. Mô phỏng thường gửi mặt nạ 0. |
| Bo nhận | `/cmd_vel`, `/beep`, `/servo_s1`, `/servo_s2` | `Twist`, `UInt16` cho còi và `Int32` cho góc servo. S1 từ −90° đến 90°, S2 từ −90° đến 20° |
| Mô phỏng bổ sung | `/odom`, `/imu/data`, `/joint_states`, `/robot_description` | Odometry dùng trong Lyo, IMU chuẩn SI, trạng thái khớp và mô hình 3D |

Để kiểm tra topic với cửa sổ giả lập đang mở, nạp môi trường ROS và chạy lệnh đọc dưới đây.

```bash
source "$LYO_WORK/x3-env.sh"
python3 rosmaster_x3.py --domain 169 --local-only --udp-only microros-check --require-encoders
```

`python3 rosmaster_x3.py microros-config-sim` tạo một cổng USB ảo `/dev/pts/…` để chạy `config_robot.py` của Yahboom với dữ liệu thử. Phiên giả lập hỗ trợ đọc phiên bản, đổi cấu hình serial hoặc Wi‑Fi UDP, miền ROS, namespace, góc bù servo và PID. Gửi `SIGUSR1` đến PID được in ra để mở lại cửa sổ cấu hình 5 giây. Thiết lập mô phỏng nằm trong bộ nhớ của phiên. Phần ROS 2 chạy trực tiếp trên Ubuntu. Kiểm tra đường truyền XRCE-DDS, Wi‑Fi/Bluetooth vật lý, nạp firmware, camera ESP32 rời và ngõ cấp nguồn thực hiện cùng phần cứng. Camera trong Lyo là RGB-D ảo cho Orbbec.

### Thử riêng bo giả lập và encoder

Trên Ubuntu, đóng cửa sổ Lyo đang mở để phiên mới nhận tùy chọn giả lập. Mở hai terminal trong thư mục dự án, đặt `LYO_WORK` như mục 1 trong cả hai và dùng cùng miền ROS riêng cho bài thử.

```bash
# Terminal 1
source "$LYO_WORK/x3-env.sh"
python3 rosmaster_x3.py --domain 169 --udp-only drive-board --simulate

# Terminal 2
python3 rosmaster_x3.py --domain 169 app --work-dir "$LYO_WORK" --drive-mode sim
```

Vào **Điều hướng → Camera + lái**, bật **Bật lái giả lập** rồi giữ một nút hướng. Camera và bốn bộ đếm encoder M1–M4 hiển thị cùng bảng lái. Nhả nút gửi tốc độ 0. Bấm **Dừng**, rời màn hình hoặc mất tiêu điểm sẽ ngắt phiên lái. Bật lại lái trước khi thử tiếp. Kênh giả lập nằm dưới `/x3/drive/sim/`.

### Kiểm tra phần mềm sau khi cập nhật

Từ thư mục dự án, nạp môi trường ROS rồi chạy bộ kiểm tra nhanh:

```bash
source "$LYO_WORK/x3-env.sh"
PYTHONPATH="$PWD:$PYTHONPATH" python3 -m unittest discover -s tests -v
```

Đóng các cửa sổ **Giả lập** đang mở trước khi chạy bài thử giao diện riêng. Bài thử này tạo xe ảo trong miền ROS nội bộ, kiểm tra camera và bảng lái cùng lúc, dừng khi mất ảnh, từ chối ảnh trễ, phục hồi ảnh không tự chạy lại và dừng khi mở Hỏi Lyo. Nó không kết nối xe thật. Ảnh kiểm tra và nhật ký nằm trong `$LYO_WORK/checks/camera-drive/`.

```bash
ROS_LOCALHOST_ONLY=1 PYTHONPATH="$PWD:$PYTHONPATH" \
  python3 tests/check_desktop_camera.py --work-dir "$LYO_WORK"
```

Kết quả kiểm tra và phần cần xác nhận trên xe thật nằm trong [VALIDATION.md](VALIDATION.md). Bài thử vòng điều khiển C được hướng dẫn riêng trong [README firmware](firmware/microros_x3/README.md).

Kiểm tra riêng quy trình **Lưu bản đồ → Tính đường với bản đồ này** bằng SLAM và Nav2 thật trên xe giả lập. Bài thử tự lưu vào thư mục kiểm tra, xác nhận dùng đúng bản đồ, đổi bản đồ đang mở, hủy chuyển bằng Dừng tất cả và không phát lệnh di chuyển:

```bash
ROS_LOCALHOST_ONLY=1 PYTHONPATH="$PWD:$PYTHONPATH" \
  python3 tests/check_desktop_map_planning.py --work-dir "$LYO_WORK"
```

### Khi có bo MicroROS ESP32-S3 mới

Đối chiếu đúng tên bo, điện áp và chân dây của nguồn, động cơ và encoder với sơ đồ Yahboom trước khi cấp nguồn. Bo mở rộng MicroROS ESP32-S3 và bo ROSMASTER X3 dùng giao thức riêng. Bắt đầu bằng cổng USB và giữ động cơ rút dây cho tới khi xác nhận phiên bản và dữ liệu. [Sơ đồ bo MicroROS và mô tả cổng](https://www.yahboom.net/study/MicroROS-Board/10603/)

Trên Pi, dùng ROS 2 Humble và Micro-ROS Agent, cùng miền ROS được cấu hình trên bo. Đặt `YAHBOOM_PORT` thành đường dẫn cổng USB của bo. Để đọc phiên bản, dừng Agent, chạy lệnh probe rồi nhấn RESET trên bo để mở cửa sổ cấu hình 5 giây. Cổng cấu hình dùng 115200 baud. Nếu bo đã được cấu hình cho chế độ serial Pi, sau khi khởi động lại hãy mở Agent ở tốc độ đã cấu hình. Ví dụ dưới đây dùng 921600 baud theo thiết lập tham chiếu. Với bo đã cấu hình Wi‑Fi UDP, chạy Agent ở IP và cổng đã chọn trong cấu hình bo. [Hướng dẫn Agent của Yahboom](https://www.yahboom.net/study/MicroROS-Board/10808/)

```bash
python3 rosmaster_x3.py microros-probe --port "$YAHBOOM_PORT"
ros2 run micro_ros_agent micro_ros_agent serial --dev "$YAHBOOM_PORT" -b 921600
# Terminal khác, khi Agent đang chạy. Thêm --namespace nếu bo có namespace.
python3 rosmaster_x3.py --domain 20 --udp-only microros-check
```

`microros-check` chỉ đọc và báo riêng bo, encoder và LiDAR. Số đếm M1–M4 lấy từ `/wheel_encoder_ports`; `/wheel_encoders` của cấu hình cũ chỉ mô tả theo vị trí bánh. `--require-encoders` yêu cầu có số đếm mới từ bo và mặt nạ lỗi bằng 0. Firmware gốc có thể phát `/scan` rỗng. YDLIDAR S2 phát `/scan` qua container `ydlidar-s2` trên Pi. Lyo bỏ qua bản tin rỗng khi cấp dữ liệu cho SLAM hoặc Nav2.

#### Chuẩn bị hiệu chuẩn encoder và odometry

Nạp môi trường ROS trên Ubuntu rồi dùng lệnh quan sát trong khoảng thời gian đo. Lệnh chỉ đọc. Mỗi cổng hiển thị số đếm tích lũy, độ thay đổi `Δ` và lỗi do bo báo. Giá trị `Δ = 0` khi bánh đứng yên là bình thường. Kiểm tra lại nếu luồng đo bị gián đoạn.

```bash
python3 rosmaster_x3.py --domain 20 --udp-only microros-check \
  --require-encoders --observe --seconds 20
```

Khi tới lượt hiệu chuẩn phần cứng, dùng một lần quan sát riêng cho mỗi phép đo sau.

1. **Encoder M1–M4.** Đối chiếu loại động cơ và chiều encoder. Trong lượt thử bánh rời sàn, dùng dấu trên từng bánh để đo cùng số vòng cho bốn bánh và ghi `Δ` có dấu theo từng cổng. Số xung mỗi vòng bằng trị tuyệt đối của `Δ` chia cho số vòng. [Bài đọc encoder Yahboom](https://www.yahboom.net/study/MicroROS-Board/10776)
2. **Đi thẳng và đi ngang.** Đánh dấu một đoạn 1 m nếu có đủ chỗ, đo quãng đường thực tế theo từng hướng và đối chiếu với X hoặc Y trong dòng `Raw odometry movement`. X dương về phía mũi, Y dương về bên trái. Thực hiện riêng từng hướng và dùng mét. [Bài hiệu chuẩn quãng đường Yahboom](https://www.yahboom.net/study/MicroROS-Board/10802)
3. **Góc quay.** Dùng mốc hướng cố định, so góc thật với góc `yaw` tích lũy. Quay trái là dương, quay phải là âm. Một vòng đủ dùng `360` độ hoặc `-360` độ theo chiều quay. [Bài hiệu chuẩn góc Yahboom](https://www.yahboom.net/study/MicroROS-Board/10803)

Nhập số đo vào công cụ tính trên Ubuntu. Ví dụ dưới dùng số liệu mẫu. Mỗi cặp là **giá trị thực tế** và **giá trị odometry**. Có thể lặp một tùy chọn để lấy hệ số trung vị của nhiều lượt đo.

```bash
python3 rosmaster_x3.py microros-calibrate --ticks 2 2080 -2084 2076 -2080
python3 rosmaster_x3.py microros-calibrate --forward 1.00 0.94 --lateral 1.00 1.07 --yaw 360 342
```

Kết quả là số xung mỗi vòng và hệ số tham khảo `thực tế / odometry` cho từng hướng. Công cụ chỉ in kết quả. Nếu sau này đổi số xung mỗi vòng, đo lại X, Y và góc trước khi dùng các hệ số. Với phòng giả lập, dùng `--domain 169 --local-only` cho bước quan sát và nhập số đo mẫu để thử bộ tính.

Khi mở Lyo bình thường trên Ubuntu, ứng dụng lấy `/odom_raw` từ MicroROS, đưa lên `/odom` và phát TF `odom → base_footprint`. Chế độ này dùng odometry của bo ngay cả khi LiDAR và camera rút dây. Nếu tệp `$LYO_WORK/x3-env.sh` cài trước đây có đặt `LYO_ODOM_SOURCE=rf2o`, bỏ dòng đó để dùng mặc định MicroROS hoặc chọn rõ `--odom-source microros`.

Odometry MicroROS mặc định đọc hệ số của xe từ `${XDG_CONFIG_HOME:-$HOME/.config}/lyorobotlidar/odometry.json` nếu tệp tồn tại. Đặt ba giá trị số `x`, `y` và `yaw` theo kết quả đã đo. Giá trị `1.0` giữ nguyên trục tương ứng. Hệ số được áp dụng vào từng bước dịch chuyển theo trục thân xe và vào TF tương ứng. Khi thay đổi tệp, khởi động lại luồng odometry MicroROS để dùng hệ số mới.

Để chạy bản đồ với odometry MicroROS, bấm **Kết nối Pi 5 → Vị trí LiDAR**. Lấy tâm hình chữ nhật bốn bánh chiếu xuống sàn làm mốc. Đo tới tâm mặt quét LiDAR theo bốn giá trị sau.

- **X** tính bằng cm, dương về phía mũi xe.
- **Y** tính bằng cm, dương về bên trái xe khi nhìn theo mũi xe.
- **Z** tính bằng cm từ sàn tới mặt phẳng quét của LiDAR.
- **Góc 0° LiDAR** tính từ hướng thẳng của mũi xe tới tia 0° trong dữ liệu quét, dương khi lệch trái. Nếu chưa biết tia 0° nằm ở đâu, để xe đứng yên và dùng một vật làm mốc trong bản quét.

Lyo lưu số đo cho lần mở tiếp theo. Nếu cấu hình robot đã cung cấp TF tới `laser_frame`, Lyo dùng TF có sẵn. Với terminal, `--laser-mount X Y Z YAW` vẫn nhận mét và radian.

```bash
python3 rosmaster_x3.py --domain 20 app --work-dir "$LYO_WORK" --odom-source microros
```

Sau khi kiểm tra cổng, dây và điện áp, kê bốn bánh rời mặt đất để thử hướng và encoder từng bánh. Dùng duy nhất một đầu phát `/cmd_vel` trong miền ROS đã chọn. Mở Lyo, bấm **Kết nối Pi 5** rồi bật **Cho phép lái bo MicroROS**. Các lệnh dưới đây dùng khi muốn mở đầu nối thủ công.

```bash
# Pi, cùng miền ROS với Agent và bo
python3 rosmaster_x3.py --domain 20 --udp-only drive-board --microros
# Ubuntu
python3 rosmaster_x3.py --domain 20 app --work-dir "$LYO_WORK" --drive-mode microros
```

Nút **Cho phép lái bo MicroROS** cần phản hồi `/odom_raw` từ đúng node, sau đó mới phát `/cmd_vel` qua phiên có giới hạn tốc độ. Firmware Lyo bổ sung số đếm từng bánh và hiển thị cổng mất xung trong bảng lái. Cơ chế dừng phía Pi gửi lệnh 0 khi mất lệnh lái hoặc mất phản hồi. Kiểm tra watchdog của firmware và cách cắt nguồn trong lượt thử xe thật. Phần tích hợp này đã thử với bo ảo.

Bảng lái MicroROS hiển thị số xung theo cổng M1–M4 khi đầu nối trên Pi nhận `/wheel_encoder_ports` từ firmware Lyo. Bạn có thể đọc số đếm khi khóa lái. Dấu gạch ngang báo chưa có dữ liệu hoặc luồng đã ngắt.

### Firmware ESP32-S3 thử nghiệm cho bánh Mecanum

Firmware gốc Yahboom MicroROS chỉ xử lý tiến/lùi và xoay. Bản thử nghiệm trong thư mục `firmware/microros_x3/` bổ sung đi ngang và hỗ trợ cả sơ đồ dây Yahboom lẫn sơ đồ Lyo trước khi đổi dây. Xem [hướng dẫn biên dịch và mô phỏng](firmware/microros_x3/README.md).

### Nếu bo mới là ROSMASTER X3 giao thức nối tiếp cũ

Khi chuyển sang thử bo thật, cài `python3-serial` trong môi trường Python ROS 2 trên Pi. Đặt `YAHBOOM_PORT` thành đường dẫn cổng của bo, ưu tiên tên ổn định trong `/dev/serial/by-id/`. Chạy một tiến trình điều khiển trên cổng đó. Sau khi kê bánh rời mặt đất và chuẩn bị cách ngắt nguồn xe, dùng cùng miền ROS ở hai máy.

```bash
# Pi, sau khi xác nhận cổng và trước khi cấp lệnh lái
python3 rosmaster_x3.py drive-board --port "$YAHBOOM_PORT" --probe

# Pi, chạy đầu nhận lái tay trong môi trường ROS 2 Humble
python3 rosmaster_x3.py --domain 20 --udp-only drive-board --port "$YAHBOOM_PORT"

# Ubuntu, đóng Lyo đang mở trước khi khởi chạy
python3 rosmaster_x3.py --domain 20 app --work-dir "$LYO_WORK" --drive-mode hardware --odom-source rf2o
```

Lệnh `--probe` đọc phiên bản firmware mà không gửi lệnh động cơ. Chế độ lái thật hiện nút **Cho phép lái bo Yahboom**. Đầu nhận xác minh firmware, chờ encoder hợp lệ và xác nhận phiên lái ở tốc độ 0 trước khi nhận lệnh chạy. Giới hạn trên Pi là 0,12 m/s theo mặt sàn và 0,35 rad/s khi xoay. Nếu mất lệnh trong 250 ms hoặc thiếu báo cáo encoder trong 400 ms, tiến trình Pi gửi tốc độ 0 vào chu kỳ kế tiếp và hủy phiên. Lyo cần được bật lái lại sau khi kết nối phục hồi.

Dùng mạng ROS riêng tin cậy cho kênh phần cứng `/x3/drive/hardware/`. Topic `/x3/drive/hardware/encoders` ghi số đếm thô theo cổng M1–M4. RF2O tiếp tục cấp `/odom`, còn Nav2 tính đường trong miền thử tại chỗ. Cơ chế dừng trên Pi phụ thuộc vào tiến trình và liên kết nối tiếp còn hoạt động. Kiểm tra chiều bánh, encoder và khả năng cắt nguồn trong lượt thử phần cứng đầu tiên. [Tài liệu bo và động cơ của Yahboom](https://www.yahboom.net/study/ROSMASTER-X3/7236/)

## 8. Mã nguồn và tệp đưa lên GitHub

```text
README.md
rosmaster_x3.py      Điểm khởi chạy app và các lệnh ROS
lyo_robot/
  desktop/           Cửa sổ GTK, bản đồ, camera và thao tác điều hướng
  vision/            Bám vạch, màu, QR, KCF, MediaPipe và YOLO
  drive.py           Phiên lái tay, encoder và kiểm tra mất lệnh
  yahboom.py         Cổng nối tiếp và bo giả lập Yahboom X3
  simulation.py      Phòng ảo, chuyển động và cảm biến giả lập
  microros.py        Giao diện, nhận diện và đầu nối lái MicroROS
  microros_sim.py    Giao diện ROS và ngoại vi MicroROS giả lập
  microros_odometry.py     Cầu odometry chỉ đọc cho MicroROS
  microros_config_sim.py    Cổng cấu hình USB giả lập
  sim_model.py       URDF bánh xe, khung và hai servo giả lập
  camera.py          Orbbec và cầu RGB-D
  lidar.py           Driver LiDAR và odometry
  mapping_2d.py      SLAM Toolbox, lưu và nạp phiên quét
  mapping_3d.py      RTAB-Map
  navigation.py      AMCL, Nav2 và cầu chuyển dữ liệu
  llm.py             Hỏi đáp theo dữ liệu cảm biến
deploy/pi5/          Dịch vụ khởi động MicroROS Agent trên Pi 5
firmware/microros_x3/ Mã nguồn firmware thử nghiệm và bài thử bánh Mecanum
tests/               Bài thử ứng dụng, MicroROS và mô phỏng
x3-slam-test.yaml    Bản đồ thử
x3-slam-test.png
```

Đưa các tệp trên vào repo. Thư mục `work/` được tạo riêng trên từng máy để chứa môi trường cài đặt, mô hình AI, nhật ký và bản đồ thực tế. Chọn từng tệp mã khi thêm vào Git.

```bash
git add -- README.md VALIDATION.md rosmaster_x3.py x3-slam-test.yaml x3-slam-test.png \
  ':(glob)lyo_robot/**/*.py' ':(glob)tests/*.py' \
  ':(glob)deploy/pi5/lyo-microros-autostart.*' \
  ':(glob)deploy/time-sync/*' ':(glob)deploy/pi5/lyo-network-ready.*' deploy/pi5/90-lyo-network \
  ':(glob)firmware/microros_x3/main/*' firmware/microros_x3/tests/drive_sim.c \
  firmware/microros_x3/{README.md,CMakeLists.txt,partitions.csv,prepare_vendor.py,sdkconfig.defaults,imu_i2c.c}
git status --short
```
