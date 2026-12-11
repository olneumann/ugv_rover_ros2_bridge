import os
import tempfile
import time
import urllib.request

from ugv_rover_camera.page import CameraPage, FrameHub, advertise_url, host_ipv4s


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
