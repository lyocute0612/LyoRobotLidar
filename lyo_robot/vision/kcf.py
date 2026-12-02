"""KCF tracker and region-of-interest handling."""

from .color_line import image_offset

class KcfObserver:
    def __init__(self, bbox):
        import cv2

        self.create = getattr(cv2, "TrackerKCF_create", None)
        if self.create is None:
            raise ValueError("KCF requires 'opencv-contrib-python==4.11.0.86' in the vision venv.")
        self.pending = bbox
        self.tracker = None
        self.shape = None
        self.state = "waiting"

    def set_roi(self, bbox):
        self.pending = tuple(bbox)

    def __call__(self, frame, depth=None):
        import cv2
        import numpy as np

        height, width = frame.shape[:2]
        box = None
        roi_error = None
        if self.tracker is not None and self.shape != (height, width):
            self.tracker = None
            self.state = "lost"
        self.shape = (height, width)
        if self.pending is not None:
            requested, self.pending = self.pending, None
            if not requested:
                self.tracker = None
                self.state = "waiting"
            else:
                x, y, w, h = requested
                if x >= 0 and y >= 0 and w >= 8 and h >= 8 and x + w <= width and y + h <= height:
                    tracker = self.create()
                    tracker.init(frame, requested)
                    # KCF trains on the first update. Use the selected frame for that update.
                    tracker.update(frame)
                    self.tracker = tracker
                    self.state = "tracking"
                    box = requested
                else:
                    roi_error = "ROI must be at least 8x8 pixels and fit inside the image."

        if box is None and self.tracker is not None:
            found, estimate = self.tracker.update(frame)
            if found:
                x, y, w, h = map(int, estimate)
                left, top = max(0, x), max(0, y)
                right, bottom = min(width, x + w), min(height, y + h)
                if right > left and bottom > top:
                    box = (left, top, right - left, bottom - top)
            if box is None:
                self.tracker = None
                self.state = "lost"

        center = distance = None
        if box is not None:
            x, y, w, h = box
            center = (x + w // 2, y + h // 2)
            if depth is not None and depth.shape == (height, width):
                cx, cy = center
                rx, ry = max(1, w // 4), max(1, h // 4)
                values = depth[cy - ry:cy + ry, cx - rx:cx + rx]
                valid = values[np.isfinite(values) & (values > 0)]
                if valid.size >= 5:
                    scale = .001 if depth.dtype == np.uint16 else 1.
                    distance = round(float(np.median(valid)) * scale, 3)
            cv2.rectangle(frame, (x, y), (x + w - 1, y + h - 1), (0, 220, 0), 2)
            cv2.circle(frame, center, 3, (255, 255, 255), -1)
        cv2.putText(frame, f"KCF: {self.state}", (8, 18), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (0, 220, 0) if box else (0, 220, 255), 1, cv2.LINE_AA)
        result = {"found": box is not None, "state": self.state, "bbox": box, "center": center,
                  "x_error": image_offset(center[0], width) if center else None, "distance_m": distance}
        if roi_error:
            result["roi_error"] = roi_error
        return result
