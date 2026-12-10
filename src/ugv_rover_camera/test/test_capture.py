import pytest

from ugv_rover_camera.capture import FrameSlot, capture_rate, clamp_quality, encode_jpeg, open_capture


def test_quality_stays_inside_1_to_100():
    assert clamp_quality(0) == 1
    assert clamp_quality(70) == 70
    assert clamp_quality(200) == 100
    assert clamp_quality("80") == 80
    assert clamp_quality("nope") == 70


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
    pytest.importorskip("cv2")
    assert open_capture("/dev/does-not-exist-ugv", 640, 480, 10.0) is None


def test_encode_jpeg_of_a_tiny_frame():
    cv2 = pytest.importorskip("cv2")
    np = pytest.importorskip("numpy")
    frame = np.zeros((4, 4, 3), dtype=np.uint8)
    frame[0, 0] = (0, 0, 255)
    payload = encode_jpeg(frame, 70)
    assert payload[:2] == b"\xff\xd8"
    decoded = cv2.imdecode(np.frombuffer(payload, dtype=np.uint8), cv2.IMREAD_COLOR)
    assert decoded.shape == (4, 4, 3)
