"""Serve the latest camera JPEG on the rover.

The page listens on the Pi, so a browser on the rover access point opens it
directly. The picture does not cross ROS.
"""

import os
import socket
import struct
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit

PAGE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>UGV camera</title>
<style>
  html, body { margin: 0; height: 100%; background: #111; color: #ddd;
    font-family: sans-serif; }
  img { display: block; width: 100%; height: calc(100% - 2.5rem); object-fit: contain; background: #000; }
  p { margin: 0; padding: 0.4rem 0.8rem; }
</style>
</head>
<body>
<img id="view" alt="waiting for the camera">
<p id="note"></p>
<script>
const view = document.getElementById("view");
const note = document.getElementById("note");
async function tick() {
  try {
    const status = await fetch("/status", {cache: "no-store"});
    note.textContent = await status.text();
  } catch (err) {
    note.textContent = "camera page lost";
  }
  view.src = "/frame.jpg?t=" + Date.now();
}
view.addEventListener("load", () => setTimeout(tick, 100));
view.addEventListener("error", () => setTimeout(tick, 400));
tick();
</script>
</body>
</html>
"""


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
            body = PAGE.encode("utf-8")
            self._send(200, "text/html; charset=utf-8", body)
            return
        if path == "/status":
            self._send(200, "text/plain; charset=utf-8", self.server.note.encode("utf-8"))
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
                self.wfile.write(header)
                self.wfile.write(payload)
                self.wfile.write(b"\r\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
            return

    def log_message(self, fmt, *args):
        return


class CameraServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True

    def __init__(self, address, hub):
        self.hub = hub
        self.note = ""
        self.running = True
        super().__init__(address, CameraHandler)


class CameraPage:
    """HTTP server. An empty host binds every interface on the rover."""

    def __init__(self, port, host=""):
        self._port = int(port)
        self._host = str(host or "").strip() or "0.0.0.0"
        self._hub = FrameHub()
        self._httpd = None
        self._thread = None
        self._url = ""
        self._note = ""

    @property
    def url(self):
        return self._url

    def set_note(self, text):
        """One line the page shows while the picture is missing."""
        self._note = str(text or "")
        httpd = self._httpd
        if httpd is not None:
            httpd.note = self._note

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
            self._httpd = CameraServer((self._host, self._port), self._hub)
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
