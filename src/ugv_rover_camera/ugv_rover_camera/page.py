"""Serve the latest camera JPEG on the rover.

The page listens on the Pi, so a browser on the rover access point opens it
directly. The picture does not cross ROS.
"""

import html
import json
import os
import socket
import struct
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import unquote_plus, urlsplit

from ugv_rover_camera.docker_ctl import DockerCtl

# Same groups as the Waveshare page, plus the ugv_vision trackers.
# id, button label, one line under the buttons.
MODES = (
    (
        "Follow",
        (
            (
                "follow",
                "Person",
                "Keep about 1 m from one person. Start runs that container on the rover.",
            ),
        ),
    ),
    (
        "Simple Detection Type",
        (
            ("off", "Off", "The picture is the camera."),
            ("motion", "Motion", "Motion in the picture, from cv_ctrl."),
            ("faces", "Faces", "Faces in the picture, from cv_ctrl."),
        ),
    ),
    (
        "Advance CV Funcs",
        (
            ("objects", "Objects", "Objects in the picture, from cv_ctrl."),
            ("color", "Color", "A color blob kept in the middle, from color_track.py."),
            ("gesture", "Hand", "A hand gesture, from gesture_ctrl.py."),
            ("kcf", "KCF", "A box followed with KCF, from kcf_track.py."),
        ),
    ),
    (
        "AprilTag",
        (
            ("apriltag", "Detect", "tag36h11 boxes, from apriltag_ctrl.py."),
            ("apriltag_0", "Center", "Spin and drive to keep a tag centered, from apriltag_track_0.py."),
            ("apriltag_1", "Dock", "Drive up to the dock frame, from apriltag_track_1.py."),
            ("apriltag_2", "Navigate", "Navigate on the map to the tag, from apriltag_track_2.py."),
        ),
    ),
    (
        "MediaPipe",
        (
            ("mp_face", "Face", "A MediaPipe face, from cv_ctrl."),
            ("mp_pose", "Pose", "A MediaPipe pose, from cv_ctrl."),
        ),
    ),
    (
        "Autodrive",
        (
            ("autodrive", "Autodrive", "Follow a line, from cv_ctrl."),
        ),
    ),
)

MODE_INDEX = {
    mode_id: (group, label, detail)
    for group, modes in MODES
    for mode_id, label, detail in modes
}

PAGE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>UGV camera</title>
<style>
  html, body { height: 100%; }
  body {
    margin: 0; background: #e4e7ee; color: #1c1f26;
    font-family: system-ui, "Segoe UI", Roboto, Helvetica, Arial, sans-serif;
    -webkit-font-smoothing: antialiased;
  }
  .shell {
    height: calc(100% - 28px); margin: 14px; box-sizing: border-box;
    background: #fff; border-radius: 28px; padding: 20px 22px 18px;
    box-shadow: 0 18px 50px rgba(28, 39, 68, 0.08);
    display: flex; flex-direction: column; min-height: 0;
  }
  .top { display: flex; align-items: center; gap: 12px; }
  .brand { display: flex; align-items: center; gap: 10px; font-weight: 700;
    font-size: 15px; letter-spacing: -0.02em; }
  .mark { width: 34px; height: 34px; border-radius: 50%; flex: none;
    background: radial-gradient(circle at 32% 30%, #8eb4ff, #2f6dff 58%, #1d4ed8);
    box-shadow: 0 6px 14px rgba(47, 109, 255, 0.32); position: relative; }
  .mark::after { content: ""; position: absolute; inset: 10px; border-radius: 50%;
    border: 2px solid #fff; }
  .heading { margin: 16px 0 14px; }
  .heading h1 { margin: 0; font-size: 32px; line-height: 1.05; font-weight: 700;
    letter-spacing: -0.04em; }
  .heading p { margin: 2px 0 0; font-size: 18px; font-weight: 500; color: #9aa3b2;
    letter-spacing: -0.02em; }
  main { display: flex; gap: 20px; flex: 1; min-height: 0; }
  .panel { box-sizing: border-box; }
  .camera { flex: 1; min-width: 0; display: flex; flex-direction: column; }
  .stage { position: relative; flex: 1; min-height: 0; border-radius: 26px;
    background: radial-gradient(ellipse at 50% 58%, #f8fafc 0%, #e8edf4 72%); }
  .camera img { display: block; width: 100%; height: 100%; object-fit: contain;
    border-radius: 26px; background: transparent; }
  #note { position: absolute; left: 14px; bottom: 14px; margin: 0; max-width: min(420px, 78%);
    background: #fff; color: #1c1f26; border-radius: 16px; padding: 10px 14px;
    font-size: 13px; font-weight: 600; line-height: 1.35;
    box-shadow: 0 10px 24px rgba(28, 39, 68, 0.12); }
  #note:empty { display: none; }
  .modes { width: 420px; display: flex; flex-direction: column; min-height: 0; overflow: auto; }
  .modes-title { margin: 2px 6px 12px; font-size: 15px; font-weight: 600;
    letter-spacing: -0.02em; color: #8b93a3; flex: none; }
  .mode-list { flex: 1; min-height: 120px; overflow: auto; padding: 2px 12px 8px 6px; }
  .modes section, .detail {
    background: #fff; border: 1px solid rgba(28, 39, 68, 0.06); border-radius: 22px;
    box-shadow: 0 10px 28px rgba(28, 39, 68, 0.07); padding: 14px 14px 12px;
    margin: 0 0 12px;
  }
  .modes h2 { margin: 0 0 10px; font-size: 15px; font-weight: 600; text-align: left;
    color: #1c1f26; letter-spacing: -0.02em; }
  .row { display: flex; flex-wrap: wrap; gap: 8px; }
  button.mode { height: 38px; padding: 0 16px; background: #f2f4f7; border: 0;
    border-radius: 999px; color: #5c6572; cursor: pointer; font: inherit;
    font-size: 14px; font-weight: 600; }
  button.mode:hover { background: #e6e9ef; color: #1c1f26; }
  button.mode:focus-visible { outline: 2px solid #2f6dff; outline-offset: 2px; }
  button.mode.active { background: #2f6dff; color: #fff; cursor: default;
    box-shadow: 0 8px 16px rgba(47, 109, 255, 0.28); }
  button.mode.active:hover { background: #2a62f0; color: #fff; }
  .detail { display: flex; gap: 12px; align-items: flex-start; flex: none;
    margin: 8px 8px 0 4px; max-height: 46%; overflow: auto; }
  .detail-mark { width: 36px; height: 36px; border-radius: 50%; flex: none;
    display: grid; place-items: center; background: #2f6dff;
    box-shadow: 0 6px 14px rgba(47, 109, 255, 0.28); }
  .detail-mark svg { display: block; }
  #mode-note { margin: 0; line-height: 1.4; font-size: 14px; font-weight: 600; color: #1c1f26; }
  #track-state { margin: 8px 0 0; line-height: 1.4; font-size: 14px; font-weight: 600; color: #1c1f26; }
  #track-state:empty { display: none; }
  #mode-foot { margin: 6px 0 0; line-height: 1.4; font-size: 13px; font-weight: 500; color: #8b93a3; }
  .run { margin-top: 0; }
  .fold { background: #fff; border: 1px solid rgba(28, 39, 68, 0.06); border-radius: 22px;
    box-shadow: 0 10px 28px rgba(28, 39, 68, 0.07); margin: 0 4px 12px; flex: none; }
  .fold summary { padding: 14px 16px; font-size: 15px; font-weight: 600; letter-spacing: -0.02em;
    cursor: pointer; list-style: none; display: flex; align-items: center; justify-content: space-between; }
  .fold summary::-webkit-details-marker { display: none; }
  .fold summary::marker { content: none; }
  .fold summary::after { content: ""; width: 8px; height: 8px; border-right: 2px solid #8b93a3;
    border-bottom: 2px solid #8b93a3; transform: rotate(-45deg); margin-right: 4px; }
  .fold[open] summary::after { transform: rotate(45deg); margin-top: -4px; }
  .fold-body { padding: 0 14px 14px; }
  .fold .mode-list { padding: 0; }
  #track-start { background: #2f6dff; color: #fff; cursor: pointer;
    box-shadow: 0 8px 16px rgba(47, 109, 255, 0.28); }
  #track-start:hover { background: #2a62f0; color: #fff; }
  #track-start.active { box-shadow: 0 0 0 3px rgba(47, 109, 255, 0.22), 0 8px 16px rgba(47, 109, 255, 0.28); }
  .mode-list::-webkit-scrollbar, .detail::-webkit-scrollbar { width: 8px; }
  .mode-list::-webkit-scrollbar-thumb, .detail::-webkit-scrollbar-thumb {
    background: #e1e4ea; border-radius: 99px; }
  @media (max-width: 860px) {
    body { overflow: auto; }
    .shell { height: auto; min-height: calc(100% - 24px); margin: 12px; }
    .heading h1 { font-size: 28px; }
    main { flex-direction: column; }
    .camera { min-height: 0; }
    .stage { flex: none; }
    .camera img { height: auto; max-height: 52vh; }
    .modes { width: auto; overflow: visible; display: block; }
    .mode-list { overflow: visible; min-height: 0; }
    .detail { max-height: none; overflow: visible; }
  }
</style>
</head>
<body>
<div class="shell">
<header class="top">
<div class="brand"><span class="mark" aria-hidden="true"></span><span>Rover</span></div>
</header>
<div class="heading">
<h1>Camera</h1>
<p>Live picture</p>
</div>
<main>
<section class="panel camera">
<div class="stage">
<img id="view" src="/stream.mjpeg" alt="waiting for the camera">
<p id="note"></p>
</div>
</section>
<section class="panel modes">
<details class="fold" open>
<summary>Auto follow</summary>
<div class="fold-body">
<div class="row run">
<button type="button" id="track-start" class="mode">Start</button>
<button type="button" id="track-stop" class="mode">Stop</button>
</div>
<p id="track-state"></p>
<p id="mode-foot">Start runs the follow container on the rover. It stays stopped until then. Stop ends it. One person is kept for 12 s when several are in view. Someone running at the rover makes it turn around and flash the lights.</p>
</div>
</details>
<details class="fold">
<summary>Tracking</summary>
<div class="fold-body">
<div class="mode-list">
<!--MODES-->
</div>
<p id="mode-note"><!--MODE_NOTE--></p>
</div>
</details>
</section>
</main>
</div>
<script>
const note = document.getElementById("note");
const modeNote = document.getElementById("mode-note");
const trackState = document.getElementById("track-state");
const startButton = document.getElementById("track-start");
const buttons = document.querySelectorAll("button[data-mode]");

function showMode(state) {
  buttons.forEach((button) => {
    button.classList.toggle("active", button.dataset.mode === state.mode);
  });
  modeNote.textContent = state.label + ". " + state.detail;
}

async function status() {
  try {
    const response = await fetch("/status", {cache: "no-store"});
    note.textContent = await response.text();
  } catch (err) {
    note.textContent = "camera page lost";
  }
}

async function currentMode() {
  try {
    const response = await fetch("/mode", {cache: "no-store"});
    showMode(await response.json());
  } catch (err) {
    modeNote.textContent = "tracking mode lost";
  }
}

buttons.forEach((button) => {
  button.addEventListener("click", async () => {
    try {
      const response = await fetch("/mode", {
        method: "POST",
        headers: {"Content-Type": "application/json"},
        body: JSON.stringify({mode: button.dataset.mode})
      });
      if (!response.ok) {
        modeNote.textContent = await response.text();
        return;
      }
      showMode(await response.json());
    } catch (err) {
      modeNote.textContent = "tracking mode lost";
    }
  });
});

function showTrack(state) {
  startButton.classList.toggle("active", !!state.running);
  trackState.textContent = state.detail || (state.running ? "following on this rover" : "stopped");
}

async function trackCommand(action) {
  try {
    const response = await fetch("/track/" + action, {
      method: "POST",
      headers: {"Content-Type": "application/json"},
      body: "{}"
    });
    const state = await response.json();
    showTrack(state);
    if (state.running) {
      currentMode();
    }
  } catch (err) {
    trackState.textContent = "follow container lost";
  }
}

async function currentTrack() {
  try {
    const response = await fetch("/track", {cache: "no-store"});
    showTrack(await response.json());
  } catch (err) {
    trackState.textContent = "follow container lost";
  }
}

document.getElementById("track-start").addEventListener("click", () => trackCommand("start"));
document.getElementById("track-stop").addEventListener("click", () => trackCommand("stop"));

status();
currentMode();
currentTrack();
setInterval(status, 2000);
setInterval(currentMode, 2000);
setInterval(currentTrack, 2000);
</script>
</body>
</html>
"""


def mode_state(mode_id):
    """Label and detail for one tracking mode."""
    found = MODE_INDEX.get(str(mode_id))
    if found is None:
        raise ValueError(f"unknown tracking mode {mode_id}")
    group, label, detail = found
    return {"mode": str(mode_id), "group": group, "label": label, "detail": detail}


def parse_mode_body(raw, content_type):
    """Mode id from a POST body. JSON `{"mode": "color"}` or a bare id."""
    text = raw.decode("utf-8", "replace").strip()
    if not text:
        raise ValueError("missing tracking mode")
    kind = (content_type or "").split(";", 1)[0].strip().lower()
    if kind == "application/json":
        try:
            data = json.loads(text)
        except json.JSONDecodeError as exc:
            raise ValueError("tracking mode must be JSON") from exc
        if not isinstance(data, dict) or "mode" not in data:
            raise ValueError("tracking mode must name mode")
        return str(data["mode"]).strip()
    if kind == "application/x-www-form-urlencoded":
        for part in text.split("&"):
            key, _, value = part.partition("=")
            if key == "mode":
                return unquote_plus(value).strip()
        raise ValueError("tracking mode must name mode")
    return text


def render_page(active):
    """The camera on the left, tracking modes on the right, one of them selected."""
    if active not in MODE_INDEX:
        active = "off"
    blocks = []
    for title, modes in MODES:
        buttons = []
        for mode_id, label, _detail in modes:
            selected = " active" if mode_id == active else ""
            buttons.append(
                f'<button type="button" class="mode{selected}" '
                f'data-mode="{html.escape(mode_id)}">{html.escape(label)}</button>'
            )
        blocks.append(
            f"<section><h2>{html.escape(title)}</h2>"
            f'<div class="row">{"".join(buttons)}</div></section>'
        )
    state = mode_state(active)
    note = html.escape(f"{state['label']}. {state['detail']}")
    return (
        PAGE.replace("<!--MODES-->", "".join(blocks)).replace("<!--MODE_NOTE-->", note)
    )


class FrameHub:
    """Latest JPEG. A reader can wait until a newer frame arrives."""

    def __init__(self):
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._payload = None
        self._seq = 0
        self._closed = False

    def store(self, payload):
        if not payload:
            return
        with self._cond:
            if self._closed:
                return
            self._seq += 1
            self._payload = bytes(payload)
            self._cond.notify_all()

    def latest(self):
        with self._lock:
            return self._seq, self._payload

    def wait_next(self, seq, timeout):
        with self._cond:
            if not self._closed and self._seq == seq:
                self._cond.wait(timeout)
            if self._closed:
                return None
            return self._seq, self._payload

    def close(self):
        with self._cond:
            self._closed = True
            self._cond.notify_all()


def iface_ipv4(name):
    """IPv4 address of one interface, or None."""
    import fcntl

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        packed = fcntl.ioctl(
            sock.fileno(),
            0x8915,  # SIOCGIFADDR
            struct.pack("256s", name.encode("utf-8")[:15]),
        )
    except OSError:
        return None
    finally:
        sock.close()
    return socket.inet_ntoa(packed[20:24])


def host_ipv4s(sysfs="/sys", address_of=None):
    """Global IPv4 addresses on real interfaces, ring address first."""
    lookup = iface_ipv4 if address_of is None else address_of
    root = os.path.join(sysfs, "class", "net")
    found = []
    if not os.path.isdir(root):
        return found
    for name in sorted(os.listdir(root)):
        if name == "lo" or name.startswith(("docker", "br-", "veth", "virbr")):
            continue
        address = lookup(name)
        if address and not address.startswith("127."):
            found.append(address)
    found.sort(key=lambda addr: (not addr.startswith("10.42."), addr))
    return found


def advertise_url(port, host, addresses):
    """URL a browser on the rover network should open."""
    host = str(host or "").strip()
    port = int(port)
    if host and host not in ("0.0.0.0", "::"):
        return f"http://{host}:{port}/"
    for address in addresses:
        if str(address).startswith("10.42."):
            return f"http://{address}:{port}/"
    for address in addresses:
        text = str(address)
        if text and not text.startswith("127."):
            return f"http://{text}:{port}/"
    return f"http://127.0.0.1:{port}/"


class CameraHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.0"

    def do_GET(self):
        path = urlsplit(self.path).path
        if path == "/":
            body = render_page(self.server.page.mode).encode("utf-8")
            self._send(200, "text/html; charset=utf-8", body)
            return
        if path == "/mode":
            body = json.dumps(self.server.page.state()).encode("utf-8")
            self._send(200, "application/json", body)
            return
        if path == "/track":
            body = json.dumps(self.server.page.tracker()).encode("utf-8")
            self._send(200, "application/json", body)
            return
        if path == "/status":
            self._send(
                200,
                "text/plain; charset=utf-8",
                self.server.page.status_line().encode("utf-8"),
            )
            return
        if path == "/frame.jpg":
            _seq, payload = self.server.hub.latest()
            if not payload:
                self.send_error(503, "no frame yet")
                return
            self._send(200, "image/jpeg", payload)
            return
        if path == "/stream.mjpeg":
            self._stream()
            return
        self.send_error(404)

    def do_POST(self):
        path = urlsplit(self.path).path
        raw = self._read_body()
        if raw is None:
            return
        if path == "/track/start":
            result = self.server.page.start_tracker()
            code = 200 if result.get("running") else 503
            self._send(code, "application/json", json.dumps(result).encode("utf-8"))
            return
        if path == "/track/stop":
            result = self.server.page.stop_tracker()
            self._send(200, "application/json", json.dumps(result).encode("utf-8"))
            return
        if path != "/mode":
            self.send_error(404)
            return
        try:
            mode_id = parse_mode_body(raw, self.headers.get("Content-Type", ""))
            state = self.server.page.set_mode(mode_id)
        except ValueError as exc:
            self._send(400, "text/plain; charset=utf-8", str(exc).encode("utf-8"))
            return
        self._send(200, "application/json", json.dumps(state).encode("utf-8"))

    def _read_body(self):
        try:
            size = int(self.headers.get("Content-Length", "0") or 0)
        except ValueError:
            size = -1
        if size < 0 or size > 4096:
            self._send(400, "text/plain; charset=utf-8", b"tracking mode is too large")
            return None
        return self.rfile.read(size) if size else b""

    def _send(self, code, content_type, body):
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _stream(self):
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        seq = 0
        pace = self.server.page.pace
        try:
            while self.server.running:
                nxt = self.server.hub.wait_next(seq, 0.5)
                if nxt is None:
                    break
                new_seq, payload = nxt
                if new_seq == seq or not payload:
                    continue
                seq = new_seq
                header = (
                    b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                    + str(len(payload)).encode("ascii")
                    + b"\r\n\r\n"
                )
                token = None if pace is None else pace.begin_send()
                try:
                    self.wfile.write(header)
                    self.wfile.write(payload)
                    self.wfile.write(b"\r\n")
                    self.wfile.flush()
                finally:
                    if token is not None:
                        pace.end_send(token)
        except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
            return

    def log_message(self, fmt, *args):
        return


class CameraServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True

    def __init__(self, address, hub, page):
        self.hub = hub
        self.page = page
        self.note = ""
        self.running = True
        super().__init__(address, CameraHandler)


class CameraPage:
    """HTTP server. An empty host binds every interface on the rover."""

    def __init__(self, port, host="", on_mode=None, pace=None, docker=None):
        self._port = int(port)
        self._host = str(host or "").strip() or "0.0.0.0"
        self._hub = FrameHub()
        self._httpd = None
        self._thread = None
        self._url = ""
        self._note = ""
        self._mode_lock = threading.Lock()
        self._mode = "off"
        self._on_mode = on_mode
        self.pace = pace
        self._docker = docker if docker is not None else DockerCtl()

    def tracker(self):
        """Whether the follow container is running on this rover."""
        return self._docker.status()

    def start_tracker(self):
        """Start person follow on the rover. The page highlights that mode."""
        result = self._docker.start("follow")
        if result.get("running"):
            self.set_mode("follow")
        return result

    def stop_tracker(self):
        """Stop the follow container. Docker sends SIGTERM so the wheels go to zero."""
        return self._docker.stop()

    @property
    def url(self):
        return self._url

    def set_note(self, text):
        """One line the page shows while the picture is missing."""
        self._note = str(text or "")
        httpd = self._httpd
        if httpd is not None:
            httpd.note = self._note

    def status_line(self):
        """Camera note, and the stream step when this page is pacing one."""
        note = self._note.strip()
        if self.pace is None:
            return note
        pace = self.pace.text()
        if note:
            return f"{note} ({pace})"
        return pace

    @property
    def mode(self):
        with self._mode_lock:
            return self._mode

    def state(self):
        """The tracking mode the page is showing."""
        return mode_state(self.mode)

    def set_mode(self, mode_id):
        """Remember one tracking mode. The same choice does not notify again."""
        state = mode_state(mode_id)
        with self._mode_lock:
            changed = state["mode"] != self._mode
            self._mode = state["mode"]
        if changed and self._on_mode is not None:
            self._on_mode(state)
        return state

    def store(self, payload):
        self._hub.store(payload)

    def start(self, on_ready=None):
        self._thread = threading.Thread(
            target=self._serve, args=(on_ready,), name="camera_page", daemon=True
        )
        self._thread.start()

    def stop(self):
        self._hub.close()
        httpd = self._httpd
        if httpd is not None:
            httpd.running = False
            httpd.shutdown()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=2.0)
        self._thread = None

    def _serve(self, on_ready):
        try:
            self._httpd = CameraServer((self._host, self._port), self._hub, self)
            self._httpd.note = self._note
        except OSError as exc:
            if on_ready is not None:
                on_ready(f"camera page cannot bind {self._host}:{self._port}: {exc}")
            return
        bound_port = self._httpd.server_address[1]
        self._url = advertise_url(bound_port, self._host, host_ipv4s())
        if on_ready is not None:
            on_ready(self._url)
        try:
            self._httpd.serve_forever(poll_interval=0.5)
        finally:
            self._httpd.server_close()
            self._httpd = None
