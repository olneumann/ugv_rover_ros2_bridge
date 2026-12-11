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
