"""Open the camera with OpenCV, the same way ugv_rpi cv_ctrl does.

``cv2.VideoCapture`` reads a USB camera that does not accept the raw MJPEG
ioctl. The Pi codec nodes, such as ``/dev/video37``, are not opened.
"""

from ugv_rover_camera.capture import camera_candidates


def order_sources(preferred, paths):
    """Configured device, then camera index 0, then the other capture nodes."""
    ordered = []

    def add(source):
        if source not in ordered:
            ordered.append(source)

    if preferred:
        add(preferred)
    add(0)
    for path in paths:
        add(path)
    return ordered


def camera_sources(preferred):
    paths = [info["path"] for info in camera_candidates(preferred=preferred or "")]
    return order_sources(preferred, paths)


class CvCamera:
    def __init__(self, source, width, height, fps):
        import cv2

        last = None
        for mjpeg in (True, False):
            cap = cv2.VideoCapture(source, cv2.CAP_V4L2)
            if not cap.isOpened():
                cap.release()
                last = OSError(f"{source} did not open")
                continue
            # One buffered frame, so the page is not a few frames behind.
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            if mjpeg:
                # MJPEG at 640x480 is usually 30 Hz. YUYV on the same USB link is slower.
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(width))
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(height))
            cap.set(cv2.CAP_PROP_FPS, float(fps))
            ok, frame = cap.read()
            if ok and frame is not None:
                self._cap = cap
                self._pending = frame
                self.width = int(frame.shape[1])
                self.height = int(frame.shape[0])
                return
            cap.release()
            last = OSError(f"{source} returned no frame")
        raise last

    def read(self):
        if self._pending is not None:
            frame = self._pending
            self._pending = None
            return frame
        ok, frame = self._cap.read()
        if not ok or frame is None:
            return None
        return frame

    def release(self):
        self._cap.release()


def open_opencv_camera(preferred, width, height, fps):
    """The first source that returns a frame, or (None, reason)."""
    try:
        import cv2  # noqa: F401
    except ImportError:
        return None, "OpenCV is not installed in the camera container"
    errors = []
    for source in camera_sources(preferred):
        try:
            return CvCamera(source, width, height, fps), ""
        except OSError as exc:
            errors.append(str(exc))
        except Exception as exc:
            errors.append(f"{source}: {exc}")
    if errors:
        return None, "; ".join(errors)
    return None, "camera did not open"


def scale_frame(frame, width, height):
    """Shrink a BGR frame. The same size comes back unchanged."""
    import cv2

    height_now, width_now = frame.shape[:2]
    width = int(width)
    height = int(height)
    if width_now == width and height_now == height:
        return frame
    return cv2.resize(frame, (width, height), interpolation=cv2.INTER_AREA)


def encode_jpeg(frame, quality=80):
    import cv2

    ok, encoded = cv2.imencode(
        ".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)]
    )
    if not ok:
        return None
    return encoded.tobytes()
