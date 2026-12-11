import os
import tempfile

from ugv_rover_camera.capture import (
    BUFFER_BYTES,
    V4L2_CAP_DEVICE_CAPS,
    V4L2_CAP_VIDEO_CAPTURE,
    V4L2_CAP_VIDEO_M2M,
    VIDIOC_QUERYCAP,
    FrameSlot,
    _size_order,
    capture_rate,
    list_video_devices,
    node_can_capture,
    open_capture,
    rank_cameras,
)


def test_querycap_ioctl_matches_the_linux_arm64_number():
    assert BUFFER_BYTES == 88
    assert VIDIOC_QUERYCAP == 0x80685600


def test_rate_stays_inside_1_to_30():
    assert capture_rate(30) == 30.0
    assert capture_rate(0) == 1.0
    assert capture_rate(120) == 60.0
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


def test_codec_nodes_are_not_cameras():
    assert node_can_capture(V4L2_CAP_DEVICE_CAPS | V4L2_CAP_VIDEO_CAPTURE, V4L2_CAP_VIDEO_CAPTURE)
    assert node_can_capture(V4L2_CAP_VIDEO_CAPTURE, 0)
    assert not node_can_capture(V4L2_CAP_DEVICE_CAPS | V4L2_CAP_VIDEO_M2M, V4L2_CAP_VIDEO_M2M)
    assert not node_can_capture(0x00800000, 0)


def test_opencv_source_order_starts_with_the_camera_then_index_zero():
    from ugv_rover_camera.opencv_cam import order_sources

    assert order_sources("/dev/video0", ["/dev/video0", "/dev/video2"]) == [
        "/dev/video0",
        0,
        "/dev/video2",
    ]


def test_overlay_add_saturates():
    from ugv_rover_camera.overlay import saturate_add

    assert saturate_add(10, 20) == 30
    assert saturate_add(200, 100) == 255


def test_jpeg_usb_camera_is_chosen_first():
    ranked = rank_cameras(
        [
            {"path": "/dev/video37", "bus": "", "formats": []},
            {"path": "/dev/video19", "bus": "usb-xhci-hcd.1", "formats": ["MJPG", "YUYV"]},
            {"path": "/dev/video0", "bus": "platform:pispbe", "formats": ["BA81"]},
        ],
        preferred="/dev/video0",
    )
    assert ranked[0]["path"] == "/dev/video19"


def test_video_device_list_is_numeric():
    with tempfile.TemporaryDirectory() as root:
        for name in ("video10", "video2", "video", "videoX", "ttyUSB0"):
            open(os.path.join(root, name), "w").close()
        assert list_video_devices(root) == [
            os.path.join(root, "video2"),
            os.path.join(root, "video10"),
        ]
