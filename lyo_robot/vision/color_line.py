"""Color target, depth and floor line recognition."""

import math

HSV_PRESETS = {
    "yellow": (19, 90, 90, 38, 255, 255),
    "red": (170, 110, 75, 10, 255, 255),
    "green": (39, 85, 60, 84, 255, 255),
    "blue": (90, 105, 65, 135, 255, 255),
    "black": (0, 0, 0, 179, 255, 65),
    "white": (0, 0, 170, 179, 65, 255),
}


def valid_hsv(values):
    if not isinstance(values, (list, tuple)) or len(values) != 6 or any(type(v) is not int for v in values):
        return False
    h1, s1, v1, h2, s2, v2 = values
    return 0 <= h1 <= 179 and 0 <= h2 <= 179 and 0 <= s1 <= s2 <= 255 and 0 <= v1 <= v2 <= 255


def sample_hsv(rgb):
    """Derive thresholds from a selected, unannotated patch of the camera image."""
    import cv2
    import numpy as np

    h, s, v = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV).reshape(-1, 3).T
    s_lo, s_hi = np.percentile(s, (10, 90))
    v_lo, v_hi = np.percentile(v, (10, 90))
    if np.median(v) < 45:
        return (0, 0, 0, 179, 255, min(255, max(50, math.ceil(v_hi) + 22)))
    if np.median(s) < 55:
        return (0, 0, max(0, math.floor(v_lo) - 28), 179, min(255, math.ceil(s_hi) + 22),
                min(255, math.ceil(v_hi) + 28))

    # Hue is circular. A red sample can contain values close to both 0 and 179.
    hue = h[(s >= 50) & (v >= 36)].astype(np.float64)
    if hue.size < max(1, h.size // 3):
        raise ValueError("Vùng chọn thiếu màu rõ. Hãy kéo một vùng nhỏ nằm trong vạch.")
    vector = np.mean(np.exp(hue * (2j * np.pi / 180)))
    if abs(vector) < .60:
        raise ValueError("Vùng chọn có nhiều màu. Hãy kéo một vùng nhỏ nằm trong vạch.")
    center = np.angle(vector) * 180 / (2 * np.pi)
    low, high = np.percentile((hue - center + 90) % 180 - 90, (10, 90))
    if high - low > 40:
        raise ValueError("Vùng chọn có nhiều màu. Hãy kéo một vùng nhỏ nằm trong vạch.")
    return (math.floor(center + low - 8) % 180, max(40, math.floor(s_lo) - 35),
            max(25, math.floor(v_lo) - 45), math.ceil(center + high + 8) % 180, 255, 255)


def image_offset(x, width):
    return round(2 * float(x) / max(1, width - 1) - 1, 3)


def largest_target(frame, hsv, minimum_area):
    import cv2

    image = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    h1, s1, v1, h2, s2, v2 = hsv
    if h1 <= h2:
        mask = cv2.inRange(image, (h1, s1, v1), (h2, s2, v2))
    else:
        low = cv2.inRange(image, (0, s1, v1), (h2, s2, v2))
        high = cv2.inRange(image, (h1, s1, v1), (179, s2, v2))
        mask = cv2.bitwise_or(low, high)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    contour = max(contours, key=cv2.contourArea, default=None)
    if contour is None:
        return None, 0.0
    fraction = cv2.contourArea(contour) / mask.size
    return (contour, fraction) if fraction >= minimum_area else (None, fraction)


def observe_line(frame, hsv, minimum_area, roi_top):
    import cv2
    import numpy as np

    height, width = frame.shape[:2]
    top = min(height - 1, int(height * roi_top))
    region = frame[top:]
    contour, fraction = largest_target(region, hsv, minimum_area)
    cv2.line(frame, (0, top), (width - 1, top), (180, 180, 180), 1)
    if contour is None or fraction > 0.72:
        return {"found": False, "x_error": None, "heading_deg": None, "roi_y": top}
    filled = np.zeros(region.shape[:2], np.uint8)
    cv2.drawContours(filled, [contour], -1, 255, cv2.FILLED)
    rows, columns = np.nonzero(filled)
    upper, lower = np.percentile(rows, (25, 75))
    near = rows >= lower
    far = rows <= upper
    nx, ny = columns[near].mean(), rows[near].mean()
    fx, fy = columns[far].mean(), rows[far].mean()
    heading = round(math.degrees(math.atan2(fx - nx, ny - fy)), 1) if ny - fy >= 4 else None
    cv2.drawContours(region, [contour], -1, (0, 220, 0), 2)
    cv2.circle(region, (round(nx), round(ny)), 4, (255, 255, 255), -1)
    if heading is not None:
        cv2.line(region, (round(nx), round(ny)), (round(fx), round(fy)), (255, 255, 255), 2)
    segment = [[round(nx), round(ny) + top], [round(fx), round(fy) + top]] if heading is not None else []
    return {"found": True, "x_error": image_offset(nx, width), "heading_deg": heading, "roi_y": top,
            "segment": segment, "area_fraction": round(fraction, 4)}


def observe_color(frame, hsv, minimum_area, depth):
    import cv2
    import numpy as np

    contour, fraction = largest_target(frame, hsv, minimum_area)
    if contour is None:
        return {"found": False, "x_error": None, "distance_m": None}
    x, y, w, h = cv2.boundingRect(contour)
    moments = cv2.moments(contour)
    center = (round(moments["m10"] / moments["m00"]), round(moments["m01"] / moments["m00"]))
    distance = None
    if depth is not None and depth.shape == frame.shape[:2]:
        mask = np.zeros(depth.shape, np.uint8)
        cv2.drawContours(mask, [contour], -1, 255, cv2.FILLED)
        mask = cv2.erode(mask, np.ones((3, 3), np.uint8))
        values = depth[mask != 0]
        valid = values[np.isfinite(values) & (values > 0)]
        if valid.size >= 5:
            scale = 0.001 if depth.dtype == np.uint16 else 1.0
            distance = round(float(np.median(valid)) * scale, 3)
    cv2.rectangle(frame, (x, y), (x + w - 1, y + h - 1), (0, 220, 0), 2)
    cv2.circle(frame, center, 4, (255, 255, 255), -1)
    if distance is not None:
        cv2.putText(frame, f"{distance:.2f} m", (x, max(16, y - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 220, 0), 1, cv2.LINE_AA)
    return {"found": True, "bbox": [x, y, w, h], "center": list(center),
            "x_error": image_offset(center[0], frame.shape[1]),
            "area_fraction": round(fraction, 4), "distance_m": distance}
