"""Read MJPEG from a V4L2 camera.

The camera compresses the frame. This module copies those JPEG bytes out.
Nothing here links OpenCV, so the container does not install it.
"""

import ctypes
import fcntl
import mmap
import os
import select
import threading

V4L2_BUF_TYPE_VIDEO_CAPTURE = 1
V4L2_MEMORY_MMAP = 1
V4L2_FIELD_NONE = 1
# fourcc MJPG, little-endian on the wire.
V4L2_PIX_FMT_MJPEG = 0x47504A4D
V4L2_PIX_FMT_JPEG = 0x4745504A
V4L2_CAP_VIDEO_CAPTURE = 0x00000001
V4L2_CAP_VIDEO_M2M_MPLANE = 0x00004000
V4L2_CAP_VIDEO_M2M = 0x00008000
V4L2_CAP_DEVICE_CAPS = 0x80000000
_JPEG_FORMATS = ("MJPG", "JPEG")


def _ioc(direction, number, size):
    return (direction << 30) | (size << 16) | (ord("V") << 8) | number


def _ior(number, size):
    return _ioc(2, number, size)


def _iow(number, size):
    return _ioc(1, number, size)


def _iowr(number, size):
    return _ioc(3, number, size)


class _Timeval(ctypes.Structure):
    _fields_ = [("sec", ctypes.c_long), ("usec", ctypes.c_long)]


class _Timecode(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("frames", ctypes.c_uint8),
        ("seconds", ctypes.c_uint8),
        ("minutes", ctypes.c_uint8),
        ("hours", ctypes.c_uint8),
        ("userbits", ctypes.c_uint8 * 4),
    ]


class _BufferMemory(ctypes.Union):
    _fields_ = [
        ("offset", ctypes.c_uint32),
        ("userptr", ctypes.c_ulong),
        ("planes", ctypes.c_void_p),
        ("fd", ctypes.c_int32),
    ]


class _V4l2Buffer(ctypes.Structure):
    _fields_ = [
        ("index", ctypes.c_uint32),
        ("type", ctypes.c_uint32),
        ("bytesused", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("field", ctypes.c_uint32),
        ("timestamp", _Timeval),
        ("timecode", _Timecode),
        ("sequence", ctypes.c_uint32),
        ("memory", ctypes.c_uint32),
        ("m", _BufferMemory),
        ("length", ctypes.c_uint32),
        ("reserved2", ctypes.c_uint32),
        ("request_fd", ctypes.c_int32),
    ]


class _PixFormat(ctypes.Structure):
    _fields_ = [
        ("width", ctypes.c_uint32),
        ("height", ctypes.c_uint32),
        ("pixelformat", ctypes.c_uint32),
        ("field", ctypes.c_uint32),
        ("bytesperline", ctypes.c_uint32),
        ("sizeimage", ctypes.c_uint32),
        ("colorspace", ctypes.c_uint32),
        ("priv", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("ycbcr_enc", ctypes.c_uint32),
        ("quantization", ctypes.c_uint32),
        ("xfer_func", ctypes.c_uint32),
    ]


class _Format(ctypes.Structure):
    class _Union(ctypes.Union):
        _fields_ = [("pix", _PixFormat), ("raw_data", ctypes.c_uint8 * 200)]

    _fields_ = [("type", ctypes.c_uint32), ("fmt", _Union)]


class _RequestBuffers(ctypes.Structure):
    _fields_ = [
        ("count", ctypes.c_uint32),
        ("type", ctypes.c_uint32),
        ("memory", ctypes.c_uint32),
        ("capabilities", ctypes.c_uint32),
        ("flags", ctypes.c_uint8),
        ("reserved", ctypes.c_uint8 * 3),
    ]


class _Fract(ctypes.Structure):
    _fields_ = [("numerator", ctypes.c_uint32), ("denominator", ctypes.c_uint32)]


class _CaptureParm(ctypes.Structure):
    _fields_ = [
        ("capability", ctypes.c_uint32),
        ("capturemode", ctypes.c_uint32),
        ("timeperframe", _Fract),
        ("extendedmode", ctypes.c_uint32),
        ("readbuffers", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32 * 4),
    ]


class _StreamParm(ctypes.Structure):
    class _Union(ctypes.Union):
        _fields_ = [("capture", _CaptureParm), ("raw_data", ctypes.c_uint8 * 200)]

    _fields_ = [("type", ctypes.c_uint32), ("parm", _Union)]


class _Capability(ctypes.Structure):
    _fields_ = [
        ("driver", ctypes.c_uint8 * 16),
        ("card", ctypes.c_uint8 * 32),
        ("bus_info", ctypes.c_uint8 * 32),
        ("version", ctypes.c_uint32),
        ("capabilities", ctypes.c_uint32),
        ("device_caps", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32 * 3),
    ]


class _FmtDesc(ctypes.Structure):
    _fields_ = [
        ("index", ctypes.c_uint32),
        ("type", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("description", ctypes.c_uint8 * 32),
        ("pixelformat", ctypes.c_uint32),
        ("mbus_code", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32 * 3),
    ]


BUFFER_BYTES = ctypes.sizeof(_V4l2Buffer)
VIDIOC_QUERYCAP = _ior(0, 104)
VIDIOC_ENUM_FMT = _iowr(2, ctypes.sizeof(_FmtDesc))
VIDIOC_S_FMT = _iowr(5, ctypes.sizeof(_Format))
VIDIOC_REQBUFS = _iowr(8, ctypes.sizeof(_RequestBuffers))
VIDIOC_QUERYBUF = _iowr(9, BUFFER_BYTES)
VIDIOC_QBUF = _iowr(15, BUFFER_BYTES)
VIDIOC_DQBUF = _iowr(17, BUFFER_BYTES)
VIDIOC_STREAMON = _iow(18, ctypes.sizeof(ctypes.c_int))
VIDIOC_STREAMOFF = _iow(19, ctypes.sizeof(ctypes.c_int))
VIDIOC_S_PARM = _iowr(22, ctypes.sizeof(_StreamParm))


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


def capture_rate(fps):
    """Hz requested from the camera and used by the publisher. Kept inside 1..30."""
    try:
        rate = float(fps)
    except (TypeError, ValueError):
        return 10.0
    if rate < 1.0:
        return 1.0
    if rate > 30.0:
        return 30.0
    return rate


def _cstr(buf):
    raw = bytes(buf).split(b"\0", 1)[0]
    return raw.decode("utf-8", "replace")


def node_can_capture(capabilities, device_caps):
    """True for a single-plane camera. Codec and metadata nodes are skipped."""
    flags = device_caps if capabilities & V4L2_CAP_DEVICE_CAPS else capabilities
    if flags & (V4L2_CAP_VIDEO_M2M | V4L2_CAP_VIDEO_M2M_MPLANE):
        return False
    return bool(flags & V4L2_CAP_VIDEO_CAPTURE)


def _fourcc(value):
    raw = int(value).to_bytes(4, "little")
    return "".join(chr(byte) if 32 <= byte < 127 else "?" for byte in raw)


def _format_names(fd):
    """Pixel formats this capture node advertises. Empty when enum is refused."""
    names = []
    for index in range(32):
        desc = _FmtDesc()
        desc.index = index
        desc.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
        try:
            fcntl.ioctl(fd, VIDIOC_ENUM_FMT, desc)
        except OSError:
            break
        names.append(_fourcc(desc.pixelformat))
    return names


def _size_order(width, height):
    """Requested size first, then the sizes a UVC camera usually accepts."""
    ordered = []
    seen = set()
    for size in (
        (int(width), int(height)),
        (640, 480),
        (320, 240),
        (800, 600),
        (1280, 720),
        (1920, 1080),
    ):
        if size[0] < 1 or size[1] < 1 or size in seen:
            continue
        seen.add(size)
        ordered.append(size)
    return ordered


def probe_video(path):
    """Camera identity, or None when the node is not a capture device."""
    try:
        fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)
    except OSError:
        try:
            fd = os.open(path, os.O_RDWR)
        except OSError:
            return None
    try:
        cap = _Capability()
        try:
            fcntl.ioctl(fd, VIDIOC_QUERYCAP, cap)
        except OSError:
            return None
        if not node_can_capture(cap.capabilities, cap.device_caps):
            return None
        return {
            "path": path,
            "card": _cstr(cap.card) or _cstr(cap.driver) or path,
            "bus": _cstr(cap.bus_info),
            "formats": _format_names(fd),
        }
    finally:
        os.close(fd)


def rank_cameras(infos, preferred=""):
    """JPEG cameras first, then USB cameras, then the configured path."""

    def key(info):
        formats = info.get("formats") or []
        jpeg = any(name in formats for name in _JPEG_FORMATS)
        usb = "usb" in (info.get("bus") or "").lower()
        chosen = info.get("path") == preferred
        return (not jpeg, not usb, not chosen, info.get("path") or "")

    return sorted(infos, key=key)


def list_video_devices(dev_dir="/dev"):
    """``/dev/videoN`` paths, numeric order."""
    found = []
    try:
        names = os.listdir(dev_dir)
    except OSError:
        return found
    for name in names:
        if not name.startswith("video"):
            continue
        suffix = name[5:]
        if not suffix.isdigit():
            continue
        found.append(os.path.join(dev_dir, name))
    found.sort(key=lambda path: int(os.path.basename(path)[5:]))
    return found


class MjpegCapture:
    """Memory-mapped V4L2 capture that yields the camera's own JPEG."""

    def __init__(self, device, width, height, fps):
        self._fd = None
        self._maps = []
        self._streaming = False
        self._type = ctypes.c_int(V4L2_BUF_TYPE_VIDEO_CAPTURE)
        self.width = int(width)
        self.height = int(height)
        last = None
        for flags in (os.O_RDWR | os.O_NONBLOCK, os.O_RDWR):
            try:
                self._fd = os.open(device, flags)
                self._configure(int(width), int(height), capture_rate(fps))
                return
            except OSError as exc:
                last = exc
                self.release()
        raise last

    def _set_format(self, width, height):
        fmt = _Format()
        fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
        fmt.fmt.pix.width = width
        fmt.fmt.pix.height = height
        fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG
        fmt.fmt.pix.field = V4L2_FIELD_NONE
        fmt.fmt.pix.sizeimage = max(int(width) * int(height), 65536)
        fcntl.ioctl(self._fd, VIDIOC_S_FMT, fmt)
        if fmt.fmt.pix.pixelformat not in (V4L2_PIX_FMT_MJPEG, V4L2_PIX_FMT_JPEG):
            raise OSError("camera did not accept MJPEG")
        self.width = int(fmt.fmt.pix.width)
        self.height = int(fmt.fmt.pix.height)

    def _configure(self, width, height, fps):
        formats = _format_names(self._fd)
        last = "camera did not accept MJPEG"
        chosen = False
        for w, h in _size_order(width, height):
            try:
                self._set_format(w, h)
                chosen = True
                break
            except OSError as exc:
                last = str(exc)
        if not chosen:
            shown = ", ".join(formats) if formats else "unreadable"
            raise OSError(f"{last} (formats: {shown})")
        parm = _StreamParm()
        parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
        parm.parm.capture.timeperframe.numerator = 1
        parm.parm.capture.timeperframe.denominator = int(fps)
        try:
            fcntl.ioctl(self._fd, VIDIOC_S_PARM, parm)
        except OSError:
            pass
        req = _RequestBuffers()
        req.count = 2
        req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
        req.memory = V4L2_MEMORY_MMAP
        fcntl.ioctl(self._fd, VIDIOC_REQBUFS, req)
        if req.count < 1:
            raise OSError("camera provided no buffers")
        for index in range(int(req.count)):
            buf = _V4l2Buffer()
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
            buf.memory = V4L2_MEMORY_MMAP
            buf.index = index
            fcntl.ioctl(self._fd, VIDIOC_QUERYBUF, buf)
            mapped = mmap.mmap(
                self._fd,
                buf.length,
                mmap.MAP_SHARED,
                mmap.PROT_READ | mmap.PROT_WRITE,
                offset=buf.m.offset,
            )
            self._maps.append(mapped)
            fcntl.ioctl(self._fd, VIDIOC_QBUF, buf)
        fcntl.ioctl(self._fd, VIDIOC_STREAMON, self._type)
        self._streaming = True

    def read(self, timeout):
        """JPEG bytes, b'' when the wait elapsed, or None when the device failed."""
        if self._fd is None:
            return None
        ready, _, _ = select.select([self._fd], [], [], max(0.0, float(timeout)))
        if not ready:
            return b""
        buf = _V4l2Buffer()
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
        buf.memory = V4L2_MEMORY_MMAP
        try:
            fcntl.ioctl(self._fd, VIDIOC_DQBUF, buf)
        except BlockingIOError:
            return b""
        except OSError:
            return None
        try:
            payload = bytes(self._maps[buf.index][: buf.bytesused])
        finally:
            try:
                fcntl.ioctl(self._fd, VIDIOC_QBUF, buf)
            except OSError:
                return None
        if len(payload) < 2 or payload[:2] != b"\xff\xd8":
            return b""
        return payload

    def release(self):
        if self._fd is None:
            return
        if self._streaming:
            try:
                fcntl.ioctl(self._fd, VIDIOC_STREAMOFF, self._type)
            except OSError:
                pass
            self._streaming = False
        for mapped in self._maps:
            mapped.close()
        self._maps = []
        os.close(self._fd)
        self._fd = None


def open_capture(device, width, height, fps):
    """An open capture, or None. ``last_error`` says why the last call failed."""
    try:
        cap = MjpegCapture(device, width, height, fps)
    except OSError as exc:
        open_capture.last_error = f"{device}: {exc}"
        return None
    open_capture.last_error = ""
    return cap


def camera_candidates(dev_dir="/dev", preferred=""):
    """Capture nodes, JPEG and USB first. Codec nodes are left out."""
    found = []
    for path in list_video_devices(dev_dir):
        info = probe_video(path)
        if info is not None:
            found.append(info)
    return rank_cameras(found, preferred)


def choose_mjpeg_device(dev_dir="/dev", width=640, height=480, fps=10):
    """Host path of a camera that accepts JPEG, or "" when none does."""
    errors = []
    candidates = camera_candidates(dev_dir)
    jpeg_first = [
        info
        for info in candidates
        if any(name in (info.get("formats") or []) for name in _JPEG_FORMATS)
    ]
    for info in jpeg_first or candidates:
        cap = open_capture(info["path"], width, height, fps)
        if cap is not None:
            cap.release()
            choose_mjpeg_device.last_error = ""
            return info["path"]
        errors.append(f"{info['path']} ({info['card']}): {open_capture.last_error}")
    if errors:
        choose_mjpeg_device.last_error = "; ".join(errors)
    elif candidates:
        shown = ", ".join(
            f"{info['path']} ({info['card']}: {' '.join(info['formats']) or 'no formats'})"
            for info in candidates
        )
        choose_mjpeg_device.last_error = f"no JPEG camera among {shown}"
    else:
        choose_mjpeg_device.last_error = "no V4L2 camera"
    return ""


open_capture.last_error = ""
choose_mjpeg_device.last_error = ""
