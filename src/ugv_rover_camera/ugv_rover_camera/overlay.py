"""Draw on top of the camera the way ugv_rpi cv_ctrl does.

Face and object code can replace the overlay later. A pixel that stays 0 is
left as the camera. Anything drawn into the overlay is painted onto the frame,
then added once more, which is what ``cv_ctrl.frame_process`` does.
"""

import threading


def saturate_add(left, right):
    total = int(left) + int(right)
    if total > 255:
        return 255
    if total < 0:
        return 0
    return total


class Overlay:
    """One BGR image. None means the picture has no boxes yet."""

    def __init__(self):
        self._lock = threading.Lock()
        self._image = None

    def set(self, image):
        with self._lock:
            self._image = None if image is None else image.copy()

    def get(self):
        with self._lock:
            image = self._image
            if image is None:
                return None
            return image.copy()


def boxes_overlay(shape, annotation):
    """BGR overlay for /track/boxes. None when there is nobody to draw.

    The follow container measures the JPEG it subscribed to, which may be a
    smaller step than the camera frame. Boxes are scaled up to this frame.
    """
    if not annotation or not annotation.get("persons"):
        return None
    import numpy as np

    height, width = int(shape[0]), int(shape[1])
    src_w = int(annotation.get("width") or 0) or width
    src_h = int(annotation.get("height") or 0) or height
    if src_w < 1 or src_h < 1:
        return None
    sx = width / float(src_w)
    sy = height / float(src_h)
    image = np.zeros((height, width, 3), np.uint8)
    locked = annotation.get("locked")
    for person in annotation["persons"]:
        x = int(person["x"] * sx)
        y = int(person["y"] * sy)
        w = max(1, int(person["w"] * sx))
        h = max(1, int(person["h"] * sy))
        mine = person.get("id") == locked
        color = (0, 255, 0) if mine else (0, 220, 255)
        _rect(image, x, y, w, h, color, 3 if mine else 2)
        _label(image, x, y, _caption(person), color)
    return image


def _caption(person):
    distance = person.get("distance_m")
    if isinstance(distance, (int, float)):
        return f"{float(distance):.1f}m"
    return ""


def _label(image, x, y, text, color):
    if not text:
        return
    try:
        import cv2
    except ImportError:
        return
    origin = (max(0, x), max(16, y - 6))
    cv2.putText(
        image, text, origin, cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA
    )


def _rect(image, x, y, w, h, color, thickness):
    height, width = image.shape[:2]
    x0 = min(max(0, x), width)
    y0 = min(max(0, y), height)
    x1 = min(max(0, x + w), width)
    y1 = min(max(0, y + h), height)
    if x1 <= x0 or y1 <= y0:
        return
    t = max(1, int(thickness))
    image[y0:min(height, y0 + t), x0:x1] = color
    image[max(y0, y1 - t):y1, x0:x1] = color
    image[y0:y1, x0:min(width, x0 + t)] = color
    image[y0:y1, max(x0, x1 - t):x1] = color


def composite(frame, overlay):
    """Return the camera frame with the overlay painted on it."""
    if overlay is None or frame is None:
        return frame
    if getattr(overlay, "shape", None) != getattr(frame, "shape", None):
        return frame
    import numpy as np

    mask = overlay.astype(bool)
    picture = frame.copy()
    picture[mask] = overlay[mask]
    mixed = picture.astype(np.uint16) + overlay.astype(np.uint16)
    np.clip(mixed, 0, 255, out=mixed)
    return mixed.astype(np.uint8)
