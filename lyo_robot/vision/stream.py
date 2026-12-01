"""ROS subscriptions, output messages and dispatch for vision modes."""

from collections import deque
from contextlib import ExitStack
import json
from time import monotonic

from ..camera import unpack_depth
from ..ros_runtime import spin, stamp_ns
from ..topics import LANDMARK_MODES, RGB, RGB_PREVIEW, VISION
from .color_line import HSV_PRESETS, observe_color, observe_line
from .kcf import KcfObserver
from .landmarks import mediapipe_observer
from .qr import observe_qr, qr_detector

def vision(args):
    with ExitStack() as resources:
        if args.mode == "kcf":
            observe = KcfObserver(args.bbox)
        elif args.mode in LANDMARK_MODES:
            observe = mediapipe_observer(args, resources)
        elif args.mode == "qr":
            detector = qr_detector()

            def observe(frame, _depth=None):
                return observe_qr(frame, detector)
        else:
            hsv = args.hsv or HSV_PRESETS[args.preset]

            def observe(frame, depth=None):
                if args.mode == "line":
                    return observe_line(frame, hsv, args.min_area, args.roi_top)
                return observe_color(frame, hsv, args.min_area, depth)

        return run_vision(args, observe)


def run_vision(args, observe):
    import cv2

    if args.image_file:
        frame = cv2.imread(str(args.image_file))
        if frame is None:
            raise ValueError(f"Cannot read image: {args.image_file}")
        print(json.dumps(observe(frame), ensure_ascii=False))
        if args.output and not cv2.imwrite(str(args.output), frame):
            raise ValueError(f"Cannot write image: {args.output}")
        return

    import rclpy
    from cv_bridge import CvBridge, CvBridgeError
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage, Image
    from std_msgs.msg import Int32MultiArray, String

    codec = CvBridge()
    compressed = args.image_topic.endswith("/compressed")
    depths = deque(maxlen=10)
    colors = deque(maxlen=4)
    next_frame = 0.0
    preferred_time = -100000.0
    rclpy.init()
    node = rclpy.create_node(f"x3_vision_{args.mode}")
    topic = f"{VISION}/{args.mode}"
    observation_pub = node.create_publisher(String, topic, 2)
    image_pub = node.create_publisher(Image, f"{topic}/image", qos_profile_sensor_data)

    def process(message, depth_message=None):
        try:
            frame = (codec.compressed_imgmsg_to_cv2(message, "bgr8") if compressed
                     else codec.imgmsg_to_cv2(message, "bgr8"))
        except (CvBridgeError, cv2.error, TypeError, ValueError) as exc:
            node.get_logger().warning(f"Could not decode color image: {exc}", throttle_duration_sec=5)
            return
        if not frame.flags.writeable:
            frame = frame.copy()
        depth = None
        if depth_message is not None:
            try:
                if isinstance(depth_message, CompressedImage):
                    depth = unpack_depth(depth_message)
                elif depth_message.encoding in ("16UC1", "32FC1"):
                    depth = codec.imgmsg_to_cv2(depth_message, "passthrough")
            except (CvBridgeError, cv2.error, TypeError, ValueError) as exc:
                node.get_logger().warning(f"Could not decode depth image: {exc}", throttle_duration_sec=5)
        try:
            observation = observe(frame, depth)
            image = codec.cv2_to_imgmsg(frame, "bgr8") if image_pub.get_subscription_count() else None
        except (CvBridgeError, cv2.error, ValueError, RuntimeError) as exc:
            node.get_logger().warning(f"Could not process frame: {exc}", throttle_duration_sec=5)
            return
        observation.update(stamp_ns=stamp_ns(message.header), frame_id=message.header.frame_id,
                           width=frame.shape[1], height=frame.shape[0])
        observation_pub.publish(String(data=json.dumps(observation, ensure_ascii=False)))
        if image is not None:
            image.header = message.header
            image_pub.publish(image)

    def flush():
        while colors:
            now, message = colors[0]
            stamp = stamp_ns(message.header)
            depth = next((candidate for candidate in reversed(depths)
                          if stamp and stamp_ns(candidate.header) == stamp
                          and candidate.header.frame_id == message.header.frame_id), None)
            if depth is None and monotonic() - now < 0.12:
                break
            colors.popleft()
            process(message, depth)

    def receive_depth(message):
        depths.append(message)
        flush()

    def receive_color(message):
        nonlocal next_frame
        now = monotonic()
        if now < next_frame:
            return
        next_frame = now + 1 / args.fps
        if args.mode == "color" and args.depth_topic:
            flush()
            if len(colors) == colors.maxlen:
                process(colors.popleft()[1])
            colors.append((now, message))
            flush()
        else:
            process(message)

    latest_image = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    if args.image_topic == RGB_PREVIEW:
        def preferred(message):
            nonlocal preferred_time
            preferred_time = monotonic()
            receive_color(message)

        def fallback(message):
            if monotonic() - preferred_time > 0.7:
                receive_color(message)

        node.create_subscription(CompressedImage, RGB_PREVIEW, preferred, latest_image)
        node.create_subscription(CompressedImage, f"{RGB}/compressed", fallback, latest_image)
    else:
        node.create_subscription(CompressedImage if compressed else Image, args.image_topic,
                                 receive_color, latest_image)
    if args.mode == "kcf":
        def receive_roi(message):
            if len(message.data) in (0, 4):
                observe.set_roi(message.data)
            else:
                node.get_logger().warning("Send an empty ROI to clear it or [x, y, width, height] to select it.")

        node.create_subscription(Int32MultiArray, f"{topic}/roi", receive_roi, 2)
    if args.mode == "color" and args.depth_topic:
        depth_type = CompressedImage if args.depth_topic.endswith("/compressedDepth") else Image
        node.create_subscription(depth_type, args.depth_topic, receive_depth, qos_profile_sensor_data)
        node.create_timer(0.05, flush)
    spin(node, rclpy)
