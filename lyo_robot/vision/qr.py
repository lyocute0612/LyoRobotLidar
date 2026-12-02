"""QR code generation and recognition using OpenCV."""


def write_qr(value, output):
    import cv2

    if not value.strip() or len(value.encode("utf-8")) > 512:
        raise ValueError("Nội dung QR cần từ 1 đến 512 byte.")
    image = cv2.QRCodeEncoder_create().encode(value)
    image = cv2.copyMakeBorder(image, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=255)
    image = cv2.resize(image, None, fx=8, fy=8, interpolation=cv2.INTER_NEAREST)
    if not cv2.imwrite(str(output), image):
        raise ValueError("Không ghi được ảnh PNG.")

def observe_qr(frame, detector):
    import cv2
    import numpy as np

    try:
        detected, decoded, points, _ = detector.detectAndDecodeMulti(frame)
        codes = list(zip(decoded, points)) if detected and points is not None else []
    except UnicodeDecodeError:
        codes = []
    if not any(value for value, _ in codes):
        try:
            value, corners, _ = detector.detectAndDecode(frame)
            codes = [(value, corners)] if value and corners is not None else []
        except UnicodeDecodeError:
            codes = []
    values, polygons = [], []
    for value, corners in codes:
        if not value:
            continue
        values.append(value)
        polygon = np.rint(corners).astype(np.int32).reshape(-1, 2)
        polygons.append(polygon.tolist())
        cv2.polylines(frame, [polygon], True, (0, 220, 0), 2)
        x, y = map(int, polygon[0])
        cv2.putText(frame, f"QR {len(values)}", (x, max(16, y - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 220, 0), 1, cv2.LINE_AA)
    return {"found": bool(values), "count": len(values), "codes": values, "polygons": polygons}


def qr_detector():
    import cv2

    if hasattr(cv2, "QRCodeEncoder_create"):
        detector = cv2.QRCodeDetector()
        sample = cv2.QRCodeEncoder_create().encode("X3")
        sample = cv2.copyMakeBorder(sample, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=255)
        sample = cv2.resize(sample, None, fx=5, fy=5, interpolation=cv2.INTER_NEAREST)
        if detector.detectAndDecode(sample)[0] == "X3":
            return detector
    raise ValueError("QR decoding requires QR-enabled OpenCV. In a Python venv with system site "
                     "packages, install 'numpy<2' and 'opencv-python-headless==4.11.0.86'.")
