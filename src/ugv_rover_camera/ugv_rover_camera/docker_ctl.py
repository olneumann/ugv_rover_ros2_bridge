"""Start and stop the follow container on the rover Docker daemon.

The camera page runs inside the camera container. The socket is the rover's
Docker, so the container this starts is on the rover, on the host network,
next to the bridge.
"""

import json
import os
import socket
from http.client import HTTPConnection
from urllib.parse import quote

API = "/v1.41"


class UnixHTTPConnection(HTTPConnection):
    def __init__(self, path):
        super().__init__("localhost")
        self._unix_path = path

    def connect(self):
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.settimeout(10)
        sock.connect(self._unix_path)
        self.sock = sock


def track_env(mode, source=None):
    """Environment for the follow container. ROS settings match this camera container."""
    source = os.environ if source is None else source
    env = [
        f"TRACK_MODE={mode}",
        "PYTHONUNBUFFERED=1",
        f"ROS_DOMAIN_ID={source.get('ROS_DOMAIN_ID') or '0'}",
        "ROS_AUTOMATIC_DISCOVERY_RANGE="
        + (source.get("ROS_AUTOMATIC_DISCOVERY_RANGE") or "SUBNET"),
    ]
    peers = str(source.get("ROS_STATIC_PEERS") or "").strip()
    if peers:
        env.append(f"ROS_STATIC_PEERS={peers}")
    return env


class DockerCtl:
    """Create, start, and stop one named container. The image is built by up.sh."""

    def __init__(self, socket_path=None, image=None, name=None, opener=None):
        self.socket_path = socket_path or os.environ.get("DOCKER_SOCKET", "/var/run/docker.sock")
        self.image = image or os.environ.get("AUTONOMY_IMAGE", "ugv_rover_autonomy:jazzy")
        self.name = name or os.environ.get("AUTONOMY_NAME", "ugv_rover_autonomy")
        self._opener = opener

    def status(self):
        try:
            code, raw = self._request("GET", f"{API}/containers/{quote(self.name)}/json")
        except OSError as exc:
            return {"running": False, "mode": "", "detail": _socket_reason(exc)}
        if code == 404:
            return {"running": False, "mode": "", "detail": "stopped"}
        if code != 200:
            return {"running": False, "mode": "", "detail": _text(raw)}
        data = json.loads(raw.decode("utf-8"))
        running = bool(data.get("State", {}).get("Running"))
        mode = _env_mode(data.get("Config", {}).get("Env") or [])
        detail = "following on this rover" if running else "stopped"
        return {"running": running, "mode": mode, "detail": detail}

    def start(self, mode, environ=None):
        """Replace any follow container and start this mode on the rover."""
        try:
            self._remove()
            code, raw = self._create(mode, environ, sound=True)
            if _sound_rejected(code, raw):
                code, raw = self._create(mode, environ, sound=False)
            if code == 404:
                return {
                    "running": False,
                    "mode": mode,
                    "detail": f"{self.image} is not built on this rover",
                }
            if code not in (200, 201):
                return {"running": False, "mode": mode, "detail": _text(raw)}
            code, raw = self._request("POST", f"{API}/containers/{quote(self.name)}/start")
            if code not in (204, 304):
                return {"running": False, "mode": mode, "detail": _text(raw)}
        except OSError as exc:
            return {"running": False, "mode": mode, "detail": _socket_reason(exc)}
        return {"running": True, "mode": mode, "detail": "following on this rover"}

    def stop(self):
        try:
            code, raw = self._request("POST", f"{API}/containers/{quote(self.name)}/stop?t=3")
        except OSError as exc:
            return {"running": False, "mode": "", "detail": _socket_reason(exc)}
        if code in (204, 304, 404):
            return {"running": False, "mode": "", "detail": "stopped"}
        return {"running": False, "mode": "", "detail": _text(raw)}

    def _create(self, mode, environ, sound):
        host = {"NetworkMode": "host", "StopTimeout": 3}
        if sound:
            host["Devices"] = [
                {
                    "PathOnHost": "/dev/snd",
                    "PathInContainer": "/dev/snd",
                    "CgroupPermissions": "rwm",
                }
            ]
        body = {"Image": self.image, "Env": track_env(mode, environ), "HostConfig": host}
        return self._request("POST", f"{API}/containers/create?name={quote(self.name)}", body)

    def _remove(self):
        name = quote(self.name)
        self._request("POST", f"{API}/containers/{name}/stop?t=3")
        self._request("DELETE", f"{API}/containers/{name}?force=1")

    def _request(self, method, path, payload=None):
        conn = self._opener() if self._opener is not None else UnixHTTPConnection(self.socket_path)
        body = None
        headers = {}
        if payload is not None:
            body = json.dumps(payload).encode("utf-8")
            headers["Content-Type"] = "application/json"
        try:
            conn.request(method, path, body=body, headers=headers)
            response = conn.getresponse()
            raw = response.read()
            return response.status, raw
        finally:
            conn.close()


def _env_mode(env):
    for item in env:
        if str(item).startswith("TRACK_MODE="):
            return str(item).split("=", 1)[1]
    return ""


def _text(raw):
    text = raw.decode("utf-8", "replace").strip()
    if text.startswith("{"):
        try:
            message = json.loads(text).get("message")
        except json.JSONDecodeError:
            message = None
        if message:
            return str(message)
    return text[:240] or "docker request failed"


def _sound_rejected(code, raw):
    """True when Docker refused the speaker device and a retry without it can work."""
    if code in (200, 201, 404):
        return False
    text = raw.lower()
    return b"snd" in text or b"device" in text


def _socket_reason(exc):
    if isinstance(exc, FileNotFoundError):
        return "Docker socket is missing. The follow container starts on the rover."
    return f"Docker on this rover: {exc}"
