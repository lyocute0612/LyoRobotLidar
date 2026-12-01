"""Map coordinates, point cloud projections and recognition overlays."""

import math

from ..topics import LANDMARK_MODES

def orientation_yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def world_to_grid(info, x, y):
    origin = info.origin.position
    yaw = orientation_yaw(info.origin.orientation)
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = x - origin.x, y - origin.y
    return (c * dx + s * dy) / info.resolution, info.height - (-s * dx + c * dy) / info.resolution


def grid_to_world(info, x, y):
    origin = info.origin.position
    yaw = orientation_yaw(info.origin.orientation)
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = x * info.resolution, (info.height - y) * info.resolution
    return origin.x + c * dx - s * dy, origin.y + s * dx + c * dy


def map_pixels(message):
    import numpy as np

    data = np.asarray(message.data, dtype=np.int16).reshape(message.info.height, message.info.width)[::-1]
    free = np.array((222, 233, 230), dtype=float)
    occupied = np.array((25, 34, 44), dtype=float)
    opacity = np.clip(data, 0, 100)[..., None] / 100
    pixels = free * (1 - opacity) + occupied * opacity
    pixels[data < 0] = (53, 75, 91)
    return pixels.astype(np.uint8).tobytes()


def sample_cloud(message, limit=7000):
    import numpy as np
    from sensor_msgs_py.point_cloud2 import read_points

    names = {field.name for field in message.fields}
    if not {"x", "y", "z"} <= names:
        return 0, None, None
    packed_color = next((name for name in ("rgb", "rgba") if name in names), None)
    fields = ("x", "y", "z", packed_color) if packed_color else ("x", "y", "z")
    points = read_points(message, field_names=fields)
    xyz = np.column_stack((points["x"], points["y"], points["z"]))
    indexes = np.flatnonzero(np.isfinite(xyz).all(axis=1))
    count = len(indexes)
    if not count:
        return 0, None, None
    indexes = indexes[::max(1, math.ceil(count / limit))]
    colors = np.broadcast_to((0.25, 0.85, 0.75), (len(indexes), 3))
    if packed_color:
        rgb = np.ascontiguousarray(points[packed_color][indexes]).view(np.uint32)
        colors = np.column_stack(((rgb >> 16) & 255, (rgb >> 8) & 255, rgb & 255)) / 255
        colors = np.clip(colors * 0.82 + (0.12, 0.18, 0.21), 0, 1)
    return count, xyz[indexes], colors


def project_cloud(points, yaw, pitch):
    import numpy as np

    x, y, z = points.T
    c, s = math.cos(yaw), math.sin(yaw)
    forward = s * x + c * y
    horizontal = c * x - s * y
    vertical = math.sin(pitch) * forward + math.cos(pitch) * z
    depth = math.cos(pitch) * forward - math.sin(pitch) * z
    return horizontal, vertical, np.argsort(depth)


def preview_paths(mode, observation, width, height):
    if (observation.get("width"), observation.get("height")) != (width, height):
        return []

    def rectangle(box):
        if not box:
            return []
        x, y, w, h = box
        return [(x, y), (x + w, y), (x + w, y + h), (x, y + h), (x, y)]

    if mode in ("color", "kcf"):
        return [rectangle(observation.get("bbox"))]
    if mode == "line":
        y = observation.get("roi_y")
        return ([[(0, y), (width, y)]] if y is not None else []) + [observation.get("segment", [])]
    if mode == "qr":
        return [points + points[:1] for points in observation.get("polygons", [])]
    if mode == "yolo":
        return [rectangle(item.get("bbox")) for item in observation.get("detections", [])]
    if mode not in LANDMARK_MODES:
        return []

    paths = []
    edges = observation.get("edges", [])
    threshold = observation.get("visibility_threshold", 0.5)
    for detection in observation.get("detections", []):
        points = {}
        for index, point in enumerate(detection.get("landmarks", [])):
            if point and 0 <= point[0] < 1 and 0 <= point[1] < 1:
                if mode == "pose" and len(point) > 3 and point[3] is not None and point[3] < threshold:
                    continue
                points[index] = (width * point[0], height * point[1])
        paths.extend((points[a], points[b]) for a, b in edges if a in points and b in points)
    return paths
