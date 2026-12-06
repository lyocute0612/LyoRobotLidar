"""Map coordinates, point cloud projections and recognition overlays."""

import math

from ..topics import LANDMARK_MODES
from .theme import MAP_PALETTE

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


def map_scale_bar(resolution, zoom, pixel_budget=112):
    """Return a readable ground distance and its length on the current map."""
    if not (math.isfinite(resolution) and math.isfinite(zoom) and resolution > 0 and zoom > 0):
        return None
    meters_per_pixel = resolution / zoom
    available = meters_per_pixel * pixel_budget
    if not math.isfinite(available) or available <= 0:
        return None
    unit = 10 ** math.floor(math.log10(available))
    if unit > available:
        unit /= 10
    if unit == 0:
        return None
    for step in (5, 2, 1):
        distance = unit * step
        if distance <= available:
            return distance, distance / meters_per_pixel
    return None


def map_pixels(message):
    import numpy as np

    data = np.asarray(message.data, dtype=np.int16).reshape(message.info.height, message.info.width)[::-1]
    free = np.array(MAP_PALETTE["free"], dtype=float)
    occupied = np.array(MAP_PALETTE["occupied"], dtype=float)
    opacity = np.clip(data, 0, 100)[..., None] / 100
    pixels = free * (1 - opacity) + occupied * opacity
    pixels[data < 0] = MAP_PALETTE["unknown"]
    return pixels.astype(np.uint8).tobytes()


def sample_cloud(message, limit=120000):
    import numpy as np
    from sensor_msgs_py.point_cloud2 import dtype_from_fields

    names = {field.name for field in message.fields}
    if not {"x", "y", "z"} <= names:
        return 0, None, None
    packed_color = next((name for name in ("rgb", "rgba") if name in names), None)
    # Respect organized-cloud row padding and byte order without modifying the
    # ROS message. FLOAT32 RGB is a bit field, never a numeric float conversion.
    dtype = dtype_from_fields(message.fields, point_step=message.point_step)
    dtype = dtype.newbyteorder(">" if message.is_bigendian else "<")
    points = np.ndarray((message.height, message.width), dtype=dtype, buffer=message.data,
                        strides=(message.row_step, message.point_step)).reshape(-1)
    xyz = np.column_stack((points["x"], points["y"], points["z"]))
    indexes = np.flatnonzero(np.isfinite(xyz).all(axis=1))
    count = len(indexes)
    if not count:
        return 0, None, None
    indexes = indexes[::max(1, math.ceil(count / limit))]
    colors = np.broadcast_to((0.25, 0.85, 0.75), (len(indexes), 3))
    if packed_color:
        packed = points[packed_color][indexes]
        rgb = packed.astype(packed.dtype.newbyteorder("="), copy=False).view(np.uint32)
        colors = np.column_stack(((rgb >> 16) & 255, (rgb >> 8) & 255, rgb & 255)) / 255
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


def cloud_pixels(points, colors, rotation, width, height, scale, offset=(0., 0.)):
    """Rasterize RGB splats with occlusion; return native Cairo ARGB32 pixels."""
    import numpy as np

    x, y, order = project_cloud(points, *rotation)
    x = x * scale + width / 2 + offset[0]
    y = height / 2 + offset[1] - y * scale
    visible = np.isfinite(x) & np.isfinite(y) & (x >= -2) & (x < width+2) & (y >= -2) & (y < height+2)
    order = order[visible[order]]
    x, y = np.rint(x[order]).astype(int), np.rint(y[order]).astype(int)
    winners = np.full((height, width), -1, dtype=np.int32)
    ranks = np.arange(len(order), dtype=np.int32)
    # Small 3x3 splats fill sampling gaps without joining separate surfaces.
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            u, v = x+dx, y+dy
            valid = (u >= 0) & (u < width) & (v >= 0) & (v < height)
            np.maximum.at(winners.ravel(), v[valid] * width + u[valid], ranks[valid])
    pixels = np.zeros((height, width), dtype=np.uint32)
    occupied = winners >= 0
    rgb = np.rint(np.clip(colors[order[winners[occupied]]], 0, 1) * 255).astype(np.uint32)
    pixels[occupied] = (0xff000000 | rgb[:, 0] << 16 | rgb[:, 1] << 8 | rgb[:, 2])
    return pixels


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
