"""Orbbec launch, RGB-D synchronization and compressed video relay."""

from collections import deque
from time import monotonic

from .ros_runtime import ros, spin, stamp_ns
from .topics import CAMERA_INFO, CAMERA_RATES, DEPTH, LOCAL_DEPTH, LOCAL_INFO, LOCAL_RGB, RGB, RGB_PREVIEW


class FrameRate:
    """Estimate throughput on the local clock without comparing host timestamps."""

    def __init__(self):
        self.samples = deque(maxlen=240)

    def record(self, now):
        self.samples.append(now)

    def rate(self, now):
        while self.samples and now - self.samples[0] > 3:
            self.samples.popleft()
        if len(self.samples) < 2 or now - self.samples[-1] > 1:
            return 0.0
        span = max(now - .15, self.samples[-1]) - self.samples[0]
        return (len(self.samples) - 1) / span if span > 0 else 0.0

def camera():
    return ros(
        "launch", "astra_camera", "astra_pro.launch.xml",
        "color_width:=320", "color_height:=240", "color_fps:=30", "uvc_camera_format:=yuyv",
        "depth_width:=320", "depth_height:=240", "depth_fps:=30", "depth_registration:=true",
        "tf_publish_rate:=0.0",
        "color_qos:=sensor_data", "depth_qos:=sensor_data",
        "color_camera_info_qos:=sensor_data", "depth_camera_info_qos:=sensor_data",
        "enable_ir:=false", "enable_point_cloud:=true", "enable_colored_point_cloud:=false",
    )


def unpack_depth(message):
    import cv2
    import numpy as np

    if not message.format.startswith("16UC1;") or len(message.data) <= 12:
        return None
    data = np.frombuffer(message.data, np.uint8, offset=12)
    image = cv2.imdecode(data, cv2.IMREAD_UNCHANGED)
    return image if image is not None and image.dtype == np.uint16 and image.ndim == 2 else None


def local_rgbd():
    import cv2
    import rclpy
    from cv_bridge import CvBridge, CvBridgeError
    from message_filters import Subscriber, TimeSynchronizer
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image

    rclpy.init()
    node = rclpy.create_node("x3_rgbd_local")
    codec = CvBridge()
    color_pub = node.create_publisher(Image, LOCAL_RGB, 4)
    depth_pub = node.create_publisher(Image, LOCAL_DEPTH, 4)
    info_pub = node.create_publisher(CameraInfo, LOCAL_INFO, 4)
    last_stamp = 0

    def receive(color, depth, info):
        nonlocal last_stamp
        stamp = stamp_ns(color.header)
        if stamp <= last_stamp or color.header.frame_id != depth.header.frame_id:
            return
        try:
            bgr = codec.compressed_imgmsg_to_cv2(color, "bgr8")
            distance = unpack_depth(depth)
            if distance is None or bgr.shape[:2] != distance.shape:
                return
            rgb_msg = codec.cv2_to_imgmsg(bgr, encoding="bgr8")
            depth_msg = codec.cv2_to_imgmsg(distance, encoding="16UC1")
        except (CvBridgeError, cv2.error, ValueError, TypeError) as exc:
            node.get_logger().warning(f"Could not decode RGB-D pair: {exc}", throttle_duration_sec=5)
            return
        last_stamp = stamp
        rgb_msg.header = depth_msg.header = color.header
        color_pub.publish(rgb_msg)
        depth_pub.publish(depth_msg)
        info_pub.publish(info)

    subscribers = [
        Subscriber(node, CompressedImage, f"{RGB}/compressed", qos_profile=qos_profile_sensor_data),
        Subscriber(node, CompressedImage, f"{DEPTH}/compressedDepth", qos_profile=qos_profile_sensor_data),
        Subscriber(node, CameraInfo, CAMERA_INFO, qos_profile=qos_profile_sensor_data),
    ]
    synchronizer = TimeSynchronizer(subscribers, queue_size=8)
    synchronizer.registerCallback(receive)
    spin(node, rclpy)


def bridge():
    from copy import deepcopy
    from struct import pack

    import cv2
    import rclpy
    from cv_bridge import CvBridge, CvBridgeError
    from message_filters import ApproximateTimeSynchronizer, Subscriber
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image
    from std_msgs.msg import Float32MultiArray

    rclpy.init()
    node = rclpy.create_node("x3_rgbd_bridge")
    codec = CvBridge()
    color_pub = node.create_publisher(CompressedImage, f"{RGB}/compressed", 2)
    depth_pub = node.create_publisher(CompressedImage, f"{DEPTH}/compressedDepth", 2)
    info_pub = node.create_publisher(CameraInfo, CAMERA_INFO, 2)
    preview_pub = node.create_publisher(
        CompressedImage, RGB_PREVIEW, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    rates_pub = node.create_publisher(Float32MultiArray, CAMERA_RATES, qos_profile_sensor_data)
    raw_rate, preview_rate, pair_rate = FrameRate(), FrameRate(), FrameRate()
    inputs = [
        Subscriber(node, Image, "/camera/color/image_raw", qos_profile=qos_profile_sensor_data),
        Subscriber(node, Image, "/camera/depth/image_raw", qos_profile=qos_profile_sensor_data),
        Subscriber(node, CameraInfo, "/camera/color/camera_info", qos_profile=qos_profile_sensor_data),
    ]
    sync = ApproximateTimeSynchronizer(inputs, queue_size=8, slop=0.045)
    # ROS compressedDepth metadata for the lossless 16-bit PNG payload.
    depth_meta = pack("<iff", 0, 0.0, 0.0)
    next_pair = 0.0
    last_stamp = 0
    last_preview_stamp = 0

    def preview(color):
        nonlocal last_preview_stamp
        raw_rate.record(monotonic())
        stamp = stamp_ns(color.header)
        # The camera emits at 30 fps. Keep every new color frame for the preview.
        if stamp <= last_preview_stamp or not preview_pub.get_subscription_count():
            return
        try:
            bgr = codec.imgmsg_to_cv2(color, "bgr8")
            ok, jpeg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 66])
        except (CvBridgeError, cv2.error, ValueError) as exc:
            node.get_logger().warning(f"Could not encode the live preview: {exc}", throttle_duration_sec=5)
            return
        if ok:
            last_preview_stamp = stamp
            preview_pub.publish(CompressedImage(header=color.header, format="bgr8; jpeg compressed bgr8",
                                                data=jpeg.tobytes()))
            preview_rate.record(monotonic())

    def publish(color, depth, info):
        nonlocal next_pair, last_stamp
        now = monotonic()
        stamp = stamp_ns(color.header)
        if now < next_pair or not stamp or stamp <= last_stamp or depth.encoding != "16UC1":
            return
        next_pair = now + 0.125
        try:
            bgr = codec.imgmsg_to_cv2(color, "bgr8")
            distances = codec.imgmsg_to_cv2(depth, "passthrough")
            jpeg_ok, jpeg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 72])
            png_ok, png = cv2.imencode(".png", distances, [cv2.IMWRITE_PNG_COMPRESSION, 1])
        except (CvBridgeError, cv2.error, ValueError) as exc:
            node.get_logger().warning(f"Could not encode RGB-D frame: {exc}", throttle_duration_sec=5)
            return
        if not (jpeg_ok and png_ok):
            node.get_logger().warning("RGB-D compression failed", throttle_duration_sec=5)
            return
        header = color.header
        last_stamp = stamp
        color_pub.publish(CompressedImage(header=header, format="bgr8; jpeg compressed bgr8",
                                          data=jpeg.tobytes()))
        depth_pub.publish(CompressedImage(header=header, format="16UC1; compressedDepth png",
                                          data=depth_meta + png.tobytes()))
        camera_info = deepcopy(info)
        camera_info.header = header
        info_pub.publish(camera_info)
        pair_rate.record(monotonic())

    def publish_rates():
        if rates_pub.get_subscription_count():
            now = monotonic()
            rates_pub.publish(Float32MultiArray(data=[stream.rate(now) for stream in
                                                      (raw_rate, preview_rate, pair_rate)]))

    sync.registerCallback(publish)
    inputs[0].registerCallback(preview)
    node.create_timer(1.0, publish_rates)
    spin(node, rclpy)
