"""MediaPipe hand, face and pose landmark observers."""

import math
import os
from pathlib import Path
from time import monotonic_ns


def hand_gesture(points):
    """Report a few distinctive finger poses independently of left/right hand."""
    fingers = ((5, 6, 8), (9, 10, 12), (13, 14, 16), (17, 18, 20))
    if len(points) < 21 or not all(points[i] for finger in fingers for i in finger):
        return None
    extended = []
    for base, joint, tip in fingers:
        a, b, c = points[base], points[joint], points[tip]
        left = tuple(x - y for x, y in zip(a, b))
        right = tuple(x - y for x, y in zip(c, b))
        length = math.hypot(*left) * math.hypot(*right)
        extended.append(bool(length and sum(x * y for x, y in zip(left, right)) / length < -.74))
    return {(False, False, False, False): "Nắm tay",
            (True, False, False, False): "Chỉ tay",
            (True, True, False, False): "Hai ngón",
            (True, True, True, True): "Bàn tay mở"}.get(tuple(extended))


def mediapipe_observer(args, resources):
    import cv2

    os.environ.setdefault("MPLCONFIGDIR", str(Path(os.environ["X3_STATE_DIR"]) / "matplotlib"))
    path = args.model.expanduser().resolve()
    if not path.is_file():
        raise ValueError(f"MediaPipe model not found: {path}")
    try:
        import mediapipe as mp
    except ImportError as exc:
        raise ValueError("Install 'mediapipe==0.10.32' in the vision venv.") from exc

    tasks = mp.tasks.vision
    running_mode = tasks.RunningMode.IMAGE if args.image_file else tasks.RunningMode.VIDEO
    common = dict(base_options=mp.tasks.BaseOptions(model_asset_path=str(path)),
                  running_mode=running_mode, min_tracking_confidence=args.confidence)
    if args.mode == "hands":
        create = tasks.HandLandmarker.create_from_options
        options = tasks.HandLandmarkerOptions(
            **common, num_hands=args.max_detections, min_hand_detection_confidence=args.confidence,
            min_hand_presence_confidence=args.confidence)
        result_field = "hand_landmarks"
        connections = tasks.HandLandmarksConnections.HAND_CONNECTIONS
    elif args.mode == "face":
        create = tasks.FaceLandmarker.create_from_options
        options = tasks.FaceLandmarkerOptions(
            **common, num_faces=args.max_detections, min_face_detection_confidence=args.confidence,
            min_face_presence_confidence=args.confidence)
        result_field = "face_landmarks"
        connections = tasks.FaceLandmarksConnections.FACE_LANDMARKS_CONTOURS
    else:
        create = tasks.PoseLandmarker.create_from_options
        options = tasks.PoseLandmarkerOptions(
            **common, num_poses=args.max_detections, min_pose_detection_confidence=args.confidence,
            min_pose_presence_confidence=args.confidence)
        result_field = "pose_landmarks"
        connections = tasks.PoseLandmarksConnections.POSE_LANDMARKS

    try:
        landmarker = resources.enter_context(create(options))
    except (ValueError, RuntimeError, OSError) as exc:
        raise ValueError(f"Cannot load the MediaPipe model for {args.mode}: {exc}") from exc
    last_ms = -1
    edges = [[edge.start, edge.end] for edge in connections]

    def observe(frame, _depth=None):
        nonlocal last_ms
        image = mp.Image(image_format=mp.ImageFormat.SRGB, data=cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
        if running_mode == tasks.RunningMode.IMAGE:
            result = landmarker.detect(image)
        else:
            last_ms = max(last_ms + 1, monotonic_ns() // 1_000_000)
            result = landmarker.detect_for_video(image, last_ms)

        height, width = frame.shape[:2]
        detections = []
        for index, landmarks in enumerate(getattr(result, result_field)):
            points = {}
            landmarks_data = []
            for i, point in enumerate(landmarks):
                valid = all(math.isfinite(value) for value in (point.x, point.y, point.z))
                coordinates = [round(point.x, 5), round(point.y, 5), round(point.z, 5)] if valid else None
                visibility = point.visibility if args.mode == "pose" else None
                if args.mode == "pose" and coordinates is not None:
                    coordinates.append(round(visibility, 4) if visibility is not None and math.isfinite(visibility) else None)
                landmarks_data.append(coordinates)
                if (valid and 0 <= point.x < 1 and 0 <= point.y < 1
                        and (visibility is None or visibility >= args.confidence)):
                    points[i] = (int(point.x * width), int(point.y * height))
            for edge in connections:
                if edge.start in points and edge.end in points:
                    cv2.line(frame, points[edge.start], points[edge.end], (0, 220, 0), 1, cv2.LINE_AA)
            if args.mode != "face":
                for point in points.values():
                    cv2.circle(frame, point, 2, (255, 255, 255), -1, cv2.LINE_AA)
            detection = {"landmarks": landmarks_data}
            if args.mode == "hands" and index < len(result.handedness) and result.handedness[index]:
                hand = result.handedness[index][0]
                detection.update(handedness=hand.category_name, score=round(hand.score, 4),
                                 gesture=hand_gesture(landmarks_data))
                if 0 in points:
                    cv2.putText(frame, hand.category_name, points[0], cv2.FONT_HERSHEY_SIMPLEX,
                                0.45, (0, 220, 255), 1, cv2.LINE_AA)
            detections.append(detection)
        return {"found": bool(detections), "count": len(detections), "detections": detections,
                "edges": edges, "visibility_threshold": args.confidence}

    return observe
