"""V4L2 open and JPEG encode for the rover camera. No ROS imports."""

import threading


class FrameSlot:
    """Latest JPEG. A frame already handed to the publisher is not handed out again."""

    def __init__(self):
        self._lock = threading.Lock()
        self._payload = None
        self._seq = 0
        self._taken = 0

    def store(self, payload):
        with self._lock:
            self._seq += 1
            self._payload = payload

    def take(self):
        with self._lock:
            if self._payload is None or self._seq == self._taken:
                return None
            self._taken = self._seq
            return self._payload


def clamp_quality(quality):
    try:
        value = int(quality)
    except (TypeError, ValueError):
        return 70
    if value < 1:
        return 1
    if value > 100:
        return 100
    return value


def capture_rate(fps):
    """Hz used for both the camera and the publisher. Kept inside 1..30."""
    try:
        rate = float(fps)
    except (TypeError, ValueError):
        return 10.0
    if rate < 1.0:
        return 1.0
    if rate > 30.0:
        return 30.0
    return rate


def open_capture(device, width, height, fps):
    import cv2

    try:
        cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
    except cv2.error:
        return None
    if cap is None or not cap.isOpened():
        if cap is not None:
            cap.release()
        return None
    fourcc = cv2.VideoWriter_fourcc(*"MJPG")
    cap.set(cv2.CAP_PROP_FOURCC, fourcc)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(width))
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(height))
    cap.set(cv2.CAP_PROP_FPS, float(fps))
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


def encode_jpeg(frame, quality):
    import cv2

    if frame is None:
        return b""
    ok, buf = cv2.imencode(
        ".jpg",
        frame,
        [int(cv2.IMWRITE_JPEG_QUALITY), clamp_quality(quality)],
    )
    if not ok:
        return b""
    return bytes(buf)
