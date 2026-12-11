import json
import os
import tempfile
import time
import urllib.error
import urllib.request

from ugv_rover_camera.page import (
    CameraPage,
    FrameHub,
    advertise_url,
    host_ipv4s,
    parse_mode_body,
    render_page,
)


def test_ring_address_is_the_one_we_advertise():
    assert advertise_url(8080, "", ["192.168.1.4", "10.42.0.154"]) == "http://10.42.0.154:8080/"
    assert advertise_url(8080, "0.0.0.0", ["10.42.0.154"]) == "http://10.42.0.154:8080/"
    assert advertise_url(8080, "192.168.1.9", ["10.42.0.154"]) == "http://192.168.1.9:8080/"
    assert advertise_url(8080, "", []) == "http://127.0.0.1:8080/"


def test_host_addresses_prefer_the_ring_and_skip_docker():
    with tempfile.TemporaryDirectory() as root:
        net = os.path.join(root, "class", "net")
        for name in ("eth0", "wlan0", "docker0"):
            os.makedirs(os.path.join(net, name))

        def lookup(name):
            return {
                "wlan0": "10.42.0.154",
                "eth0": "192.168.1.4",
                "docker0": "172.17.0.1",
            }.get(name)

        assert host_ipv4s(sysfs=root, address_of=lookup) == ["10.42.0.154", "192.168.1.4"]


def test_page_serves_the_latest_jpeg():
    hub = FrameHub()
    hub.store(b"\xff\xd8jpeg")
    seq, payload = hub.latest()
    assert seq == 1
    assert payload == b"\xff\xd8jpeg"
    page = CameraPage(0, "127.0.0.1")
    page.start()
    for _ in range(50):
        if page.url:
            break
        time.sleep(0.02)
    assert page.url.startswith("http://127.0.0.1:")
    page.set_note("camera closed")
    with urllib.request.urlopen(page.url + "status", timeout=2) as response:
        assert response.status == 200
        assert response.read() == b"camera closed"
    page.store(b"\xff\xd8frame")
    with urllib.request.urlopen(page.url + "frame.jpg", timeout=2) as response:
        assert response.status == 200
        assert response.read() == b"\xff\xd8frame"
    page.stop()


def test_page_puts_the_camera_left_and_the_modes_right():
    html = render_page("off")
    camera = html.index('class="panel camera"')
    modes = html.index('class="panel modes"')
    assert camera < modes
    follow = html.index('<details class="fold" open>')
    tracking = html.index("<summary>Tracking</summary>")
    assert follow < tracking
    assert html.index("<summary>Auto follow</summary>") < tracking
    assert "Follow" in html
    assert 'id="track-start"' in html
    assert 'id="track-stop"' in html
    assert "on the rover" in html
    assert "Simple Detection Type" in html
    assert "Advance CV Funcs" in html
    assert "AprilTag" in html
    assert "MediaPipe" in html
    assert "Autodrive" in html
    assert 'class="mode active" data-mode="off"' in html
    for mode_id in (
        "follow",
        "motion",
        "faces",
        "objects",
        "color",
        "gesture",
        "kcf",
        "apriltag",
        "apriltag_0",
        "apriltag_1",
        "apriltag_2",
        "mp_face",
        "mp_pose",
        "autodrive",
    ):
        assert f'data-mode="{mode_id}"' in html
    chosen = render_page("color")
    assert 'class="mode active" data-mode="color"' in chosen
    assert "color_track.py" in chosen
    assert 'class="mode active" data-mode="off"' not in chosen


def test_mode_body_accepts_json_or_a_form_field():
    assert parse_mode_body(b'{"mode": "kcf"}', "application/json") == "kcf"
    assert parse_mode_body(b"mode=apriltag_1", "application/x-www-form-urlencoded") == "apriltag_1"
    assert parse_mode_body(b"faces", "text/plain") == "faces"
    for raw, kind in (
        (b"", "text/plain"),
        (b"{", "application/json"),
        (b"[]", "application/json"),
        (b"other=1", "application/x-www-form-urlencoded"),
    ):
        try:
            parse_mode_body(raw, kind)
        except ValueError:
            continue
        raise AssertionError(f"accepted {raw!r}")


def _wait_url(page):
    for _ in range(50):
        if page.url:
            return page.url
        time.sleep(0.02)
    raise AssertionError("camera page did not bind")


def test_choosing_a_mode_is_remembered_and_notified_once():
    chosen = []
    page = CameraPage(0, "127.0.0.1", on_mode=chosen.append)
    page.start()
    url = _wait_url(page)
    try:
        with urllib.request.urlopen(url + "mode", timeout=2) as response:
            state = json.loads(response.read().decode("utf-8"))
        assert state["mode"] == "off"
        request = urllib.request.Request(
            url + "mode",
            data=b'{"mode": "apriltag_0"}',
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(request, timeout=2) as response:
            state = json.loads(response.read().decode("utf-8"))
        assert response.status == 200
        assert state["label"] == "Center"
        assert state["detail"].startswith("Spin and drive")
        assert page.mode == "apriltag_0"
        assert len(chosen) == 1
        again = urllib.request.Request(
            url + "mode",
            data=b"mode=apriltag_0",
            headers={"Content-Type": "application/x-www-form-urlencoded"},
            method="POST",
        )
        with urllib.request.urlopen(again, timeout=2) as response:
            assert json.loads(response.read().decode("utf-8"))["mode"] == "apriltag_0"
        assert len(chosen) == 1
        with urllib.request.urlopen(url, timeout=2) as response:
            html = response.read().decode("utf-8")
        assert 'class="mode active" data-mode="apriltag_0"' in html
        bad = urllib.request.Request(
            url + "mode",
            data=b'{"mode": "nope"}',
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        try:
            urllib.request.urlopen(bad, timeout=2)
        except urllib.error.HTTPError as exc:
            assert exc.code == 400
            assert b"unknown tracking mode" in exc.read()
        else:
            raise AssertionError("unknown mode was accepted")
        assert page.mode == "apriltag_0"
    finally:
        page.stop()


class _Docker:
    def __init__(self):
        self.running = False
        self.started = []

    def status(self):
        if self.running:
            return {"running": True, "mode": "follow", "detail": "following on this rover"}
        return {"running": False, "mode": "", "detail": "stopped"}

    def start(self, mode, environ=None):
        self.started.append(mode)
        self.running = True
        return {"running": True, "mode": mode, "detail": "following on this rover"}

    def stop(self):
        self.running = False
        return {"running": False, "mode": "", "detail": "stopped"}


def test_start_and_stop_talk_to_the_rover_container():
    docker = _Docker()
    page = CameraPage(0, "127.0.0.1", docker=docker)
    page.start()
    url = _wait_url(page)
    try:
        with urllib.request.urlopen(url + "track", timeout=2) as response:
            assert json.loads(response.read().decode("utf-8"))["running"] is False
        request = urllib.request.Request(url + "track/start", data=b"{}", method="POST")
        with urllib.request.urlopen(request, timeout=2) as response:
            state = json.loads(response.read().decode("utf-8"))
        assert response.status == 200
        assert state["running"] is True
        assert docker.started == ["follow"]
        assert page.mode == "follow"
        stop = urllib.request.Request(url + "track/stop", data=b"{}", method="POST")
        with urllib.request.urlopen(stop, timeout=2) as response:
            state = json.loads(response.read().decode("utf-8"))
        assert state["detail"] == "stopped"
        assert docker.running is False
        assert page.mode == "follow"
    finally:
        page.stop()
