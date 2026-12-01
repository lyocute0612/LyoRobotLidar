"""YOLO object detection from the ROS RGB camera."""

import json
import os
from time import monotonic

from ..ros_runtime import spin, stamp_ns
from ..topics import YOLO_DETECTIONS, YOLO_IMAGE

def yolo(args, state):
    import cv2
    import rclpy
    from cv_bridge import CvBridge, CvBridgeError
    from sensor_msgs.msg import CompressedImage, Image
    from std_msgs.msg import String

    os.environ.setdefault("YOLO_CONFIG_DIR", str(state / "ultralytics"))
    os.environ.setdefault("MPLCONFIGDIR", str(state / "matplotlib"))
    if args.device == "cpu":
        os.environ.setdefault("OMP_WAIT_POLICY", "PASSIVE")
        os.environ.setdefault("GOMP_SPINCOUNT", "0")
    from ultralytics import YOLO

    model = YOLO(args.model)
    if args.device == "cpu":
        import numpy as np
        import torch

        torch.set_num_interop_threads(1)
        # Ultralytics selects the device on the first prediction and resets the CPU pool.
        model.predict(np.zeros((240, 320, 3), dtype=np.uint8), device="cpu", imgsz=320, verbose=False)
        torch.set_num_threads(args.threads)
    codec = CvBridge()
    compressed = args.image_topic.endswith("/compressed")
    rclpy.init()
    node = rclpy.create_node("x3_yolo")
    output = node.create_publisher(Image, YOLO_IMAGE, 1)
    observations = node.create_publisher(String, YOLO_DETECTIONS, 2)
    next_frame = 0.0

    def detect(message):
        nonlocal next_frame
        now = monotonic()
        if now < next_frame:
            return
        next_frame = now + 1 / args.fps
        try:
            frame = (codec.compressed_imgmsg_to_cv2(message, "bgr8") if compressed
                     else codec.imgmsg_to_cv2(message, "bgr8"))
        except (CvBridgeError, cv2.error, ValueError, TypeError) as exc:
            node.get_logger().warning(f"Could not decode YOLO frame: {exc}", throttle_duration_sec=5)
            return
        result = model.predict(frame, device=args.device, imgsz=320, verbose=False)[0]
        if output.get_subscription_count():
            image = codec.cv2_to_imgmsg(result.plot(), encoding="bgr8")
            image.header = message.header
            output.publish(image)
        detections = []
        if result.boxes is not None:
            classes = result.boxes.cls[:15].int().cpu().tolist()
            confidences = result.boxes.conf[:15].cpu().tolist()
            bounds = result.boxes.xyxy[:15].int().cpu().tolist()
            detections = [{"label": result.names[index], "confidence": round(confidence, 3),
                           "bbox": [left, top, right - left, bottom - top]}
                          for index, confidence, (left, top, right, bottom) in zip(classes, confidences, bounds)]
        observations.publish(String(data=json.dumps({
            "detections": detections, "stamp_ns": stamp_ns(message.header),
            "width": frame.shape[1], "height": frame.shape[0],
        })))

    from rclpy.qos import qos_profile_sensor_data

    node.create_subscription(CompressedImage if compressed else Image, args.image_topic,
                             detect, qos_profile_sensor_data)
    spin(node, rclpy)
