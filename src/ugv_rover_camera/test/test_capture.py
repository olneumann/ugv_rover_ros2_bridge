import os
import tempfile

from ugv_rover_camera.capture import (
    BUFFER_BYTES,
    VIDIOC_QUERYCAP,
    FrameSlot,
    _size_order,
    capture_rate,
    list_video_devices,
    open_capture,
)


def test_querycap_ioctl_matches_the_linux_arm64_number():
    assert BUFFER_BYTES == 88
    assert VIDIOC_QUERYCAP == 0x80685600


def test_rate_stays_inside_1_to_30():
    assert capture_rate(10) == 10.0
    assert capture_rate(0) == 1.0
    assert capture_rate(120) == 30.0
    assert capture_rate("nope") == 10.0


def test_slot_hands_each_frame_out_once():
    slot = FrameSlot()
    assert slot.take() is None
    slot.store(b"a")
    assert slot.take() == b"a"
    assert slot.take() is None
    slot.store(b"b")
    assert slot.take() == b"b"


def test_missing_device_does_not_open():
    assert open_capture("/dev/does-not-exist-ugv", 640, 480, 10.0) is None
    assert "does-not-exist-ugv" in open_capture.last_error


def test_size_order_starts_with_the_request_and_skips_duplicates():
    assert _size_order(640, 480)[0] == (640, 480)
    assert _size_order(640, 480).count((640, 480)) == 1
    assert (320, 240) in _size_order(1920, 1080)


def test_video_device_list_is_numeric():
    with tempfile.TemporaryDirectory() as root:
        for name in ("video10", "video2", "video", "videoX", "ttyUSB0"):
            open(os.path.join(root, name), "w").close()
        assert list_video_devices(root) == [
            os.path.join(root, "video2"),
            os.path.join(root, "video10"),
        ]
