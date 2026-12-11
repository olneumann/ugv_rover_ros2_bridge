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

# Same groups as the Waveshare page, plus the ugv_vision trackers.
# id, button label, one line under the buttons.
MODES = (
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
  body { margin: 0; background: #1e1e20; color: #d8d8d8; font-family: sans-serif; }
  main { display: flex; gap: 12px; height: 100%; box-sizing: border-box; padding: 12px; }
  .panel { border: 1px solid rgba(202, 213, 255, 0.1); border-radius: 10px;
    box-shadow: 0 4px 10px rgba(0, 0, 0, 0.3); box-sizing: border-box; }
  .camera { flex: 1; min-width: 0; display: flex; flex-direction: column; padding: 12px; }
  h1 { margin: 0 0 10px; font-size: 1.1rem; font-weight: 600; color: #4ff5c0; }
  .camera img { flex: 1; min-height: 0; width: 100%; object-fit: contain;
    background: #000; border-radius: 4px; }
  #note { margin: 8px 0 0; }
  #note:empty { display: none; }
  .modes { width: 480px; overflow: auto; padding: 12px 16px 16px; }
  .modes h2 { margin: 18px 0 8px; font-size: 0.95rem; font-weight: 400;
    text-align: center; opacity: 0.55; }
  .modes section:first-of-type h2 { margin-top: 4px; }
  .row { display: flex; flex-wrap: wrap; justify-content: center; gap: 8px; }
  button.mode { width: 138px; height: 48px; padding: 0 8px; background: transparent;
    border: 1px solid rgba(202, 213, 255, 0.1); border-radius: 3px; color: #d8d8d8;
    cursor: pointer; font: inherit; }
  button.mode:hover { border-color: rgba(202, 213, 255, 0.3); }
  button.mode.active { color: #4ff5c0; cursor: default;
    border-color: rgba(202, 213, 255, 0.15);
    background-image: linear-gradient(to bottom right, rgba(202, 213, 255, 0.15), rgba(202, 213, 255, 0.05)); }
  #mode-note { margin: 16px 0 0; line-height: 1.4; color: #4ff5c0; }
  #mode-foot { margin: 8px 0 0; line-height: 1.4; opacity: 0.7; }
  @media (max-width: 860px) {
    main { flex-direction: column; height: auto; min-height: 100%; }
    .camera { min-height: 60vh; }
    .modes { width: auto; }
  }
</style>
</head>
<body>
<main>
<section class="panel camera">
<h1>Camera</h1>
<img id="view" src="/stream.mjpeg" alt="waiting for the camera">
<p id="note"></p>
</section>
<section class="panel modes">
<h1>Tracking</h1>
<!--MODES-->
<p id="mode-note"><!--MODE_NOTE--></p>
<p id="mode-foot">The choice stays on the rover. The picture is still the camera until that tracker draws on it.</p>
</section>
</main>
<script>
const note = document.getElementById("note");
const modeNote = document.getElementById("mode-note");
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

status();
currentMode();
setInterval(status, 2000);
setInterval(currentMode, 2000);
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
        if path != "/mode":
            self.send_error(404)
            return
        try:
            size = int(self.headers.get("Content-Length", "0") or 0)
        except ValueError:
            size = -1
        if size < 0 or size > 4096:
            self._send(400, "text/plain; charset=utf-8", b"tracking mode is too large")
            return
        raw = self.rfile.read(size) if size else b""
        try:
            mode_id = parse_mode_body(raw, self.headers.get("Content-Type", ""))
            state = self.server.page.set_mode(mode_id)
        except ValueError as exc:
            self._send(400, "text/plain; charset=utf-8", str(exc).encode("utf-8"))
            return
        self._send(200, "application/json", json.dumps(state).encode("utf-8"))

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

    def __init__(self, port, host="", on_mode=None, pace=None):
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
