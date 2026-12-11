import json

from ugv_rover_camera.docker_ctl import DockerCtl, track_env


class _Resp:
    def __init__(self, status, body=b""):
        self.status = status
        self._body = body if isinstance(body, bytes) else body.encode("utf-8")

    def read(self):
        return self._body


class _Conn:
    def __init__(self, respond, calls):
        self._respond = respond
        self._calls = calls
        self._resp = None

    def request(self, method, path, body=None, headers=None):
        self._calls.append((method, path, body))
        self._resp = self._respond(method, path, body)

    def getresponse(self):
        return self._resp

    def close(self):
        return None


def _ctl(respond):
    calls = []

    def opener():
        return _Conn(respond, calls)

    ctl = DockerCtl(image="ugv_rover_autonomy:jazzy", name="ugv_rover_autonomy", opener=opener)
    return ctl, calls


def test_track_env_copies_the_rover_ros_settings():
    env = track_env("follow", {"ROS_DOMAIN_ID": "0", "ROS_STATIC_PEERS": "10.42.0.1"})
    assert "TRACK_MODE=follow" in env
    assert "ROS_DOMAIN_ID=0" in env
    assert "ROS_STATIC_PEERS=10.42.0.1" in env
    assert "ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET" in env


def test_start_creates_a_host_network_container_on_this_docker():
    def respond(method, path, body):
        if method == "POST" and path.endswith("/start"):
            return _Resp(204)
        if method == "POST" and "create" in path:
            return _Resp(201, '{"Id":"abc"}')
        return _Resp(404, '{"message":"missing"}')

    ctl, calls = _ctl(respond)
    result = ctl.start("follow", environ={"ROS_DOMAIN_ID": "0", "ROS_STATIC_PEERS": "10.42.0.1"})
    assert result == {"running": True, "mode": "follow", "detail": "following on this rover"}
    created = [body for method, path, body in calls if method == "POST" and "create" in path]
    spec = json.loads(created[0].decode("utf-8"))
    assert spec["Image"] == "ugv_rover_autonomy:jazzy"
    assert spec["HostConfig"]["NetworkMode"] == "host"
    assert spec["HostConfig"]["Devices"][0]["PathOnHost"] == "/dev/snd"
    assert "TRACK_MODE=follow" in spec["Env"]
    assert "ROS_STATIC_PEERS=10.42.0.1" in spec["Env"]


def test_a_missing_speaker_retries_without_the_device():
    creates = []

    def respond(method, path, body):
        if method == "POST" and path.endswith("/start"):
            return _Resp(204)
        if method == "POST" and "create" in path:
            creates.append(json.loads(body.decode("utf-8")))
            if len(creates) == 1:
                return _Resp(500, '{"message":"error gathering device information while adding custom device /dev/snd"}')
            return _Resp(201, '{"Id":"abc"}')
        return _Resp(404, "{}")

    ctl, _calls = _ctl(respond)
    result = ctl.start("follow", environ={})
    assert result["running"] is True
    assert "Devices" in creates[0]["HostConfig"]
    assert "Devices" not in creates[1]["HostConfig"]


def test_a_missing_image_is_reported_and_the_container_stays_down():
    def respond(method, path, body):
        if "create" in path:
            return _Resp(404, '{"message":"No such image"}')
        return _Resp(404, "{}")

    ctl, _calls = _ctl(respond)
    result = ctl.start("follow", environ={})
    assert result["running"] is False
    assert "not built on this rover" in result["detail"]


def test_stop_is_a_sigterm_to_the_named_container():
    def respond(method, path, body):
        assert path.endswith("/stop?t=3")
        return _Resp(204)

    ctl, calls = _ctl(respond)
    assert ctl.stop()["detail"] == "stopped"
    assert calls[0][0] == "POST"


def test_status_reads_the_running_mode():
    body = json.dumps(
        {"State": {"Running": True}, "Config": {"Env": ["TRACK_MODE=follow", "ROS_DOMAIN_ID=0"]}}
    )

    def respond(method, path, body_ignored):
        return _Resp(200, body)

    ctl, _calls = _ctl(respond)
    assert ctl.status() == {
        "running": True,
        "mode": "follow",
        "detail": "following on this rover",
    }
