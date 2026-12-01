"""Name and visible modes of the LyoRobotLidar desktop app."""

from ..topics import VISION_MODES

DESKTOP_NAME = "LyoRobotLidar"

DESKTOP_ID = "org.lyorobot.LyoRobotLidar"

DESKTOP_GROUPS = {
    "mapping2d": "Quét bản đồ 2D",
    "mapping3d": "Quét và định vị 3D",
    "vision": "Nhận diện và theo dõi",
    "navigation": "AMCL và Nav2 thử tại chỗ",
    "llm": "Hỏi đáp trên máy",
}

DESKTOP_VIEWS = {
    "camera": "Camera Orbbec", "line": "Nhận diện vạch", "color": "Theo dõi màu",
    "qr": "Đọc mã QR", "kcf": "Theo dõi KCF", "hands": "Bàn tay",
    "face": "Khuôn mặt", "pose": "Tư thế", "yolo": "Vật thể YOLO",
    "map2d": "Bản đồ 2D trực tiếp", "map3d": "Bản đồ 3D",
    "plan": "Thử tính đường Nav2", "archive": "Bản đồ đã lưu", "drive": "Thử bảng điều khiển",
}

MAP_VIEWS = ("map2d", "map3d", "plan", "archive")
AI_VIEWS = (*VISION_MODES, "yolo")
