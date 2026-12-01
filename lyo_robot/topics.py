"""ROS topics and mode names shared by robot and workstation."""

RGB = "/x3/rgbd/color"
RGB_PREVIEW = f"{RGB}/preview/compressed"
CAMERA_RATES = "/x3/rgbd/rates"
DEPTH = "/x3/rgbd/depth"
CAMERA_INFO = "/x3/rgbd/camera_info"
STABLE_SCAN = "/x3/scan/stable"
LOCAL_RGB = "/x3/rgbd/local/color"
LOCAL_DEPTH = "/x3/rgbd/local/depth"
LOCAL_INFO = "/x3/rgbd/local/camera_info"
YOLO_IMAGE = "/x3/yolo/image"
YOLO_DETECTIONS = "/x3/yolo/detections"
VISION = "/x3/vision"
LANDMARK_MODES = ("hands", "face", "pose")
VISION_MODES = ("line", "color", "qr", "kcf", *LANDMARK_MODES)
JOY = "/x3/teleop/joy"
JOY_VELOCITY = "/x3/teleop/joy_cmd_vel"
