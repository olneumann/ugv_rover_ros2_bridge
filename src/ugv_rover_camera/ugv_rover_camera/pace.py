"""Shrink the camera stream while a viewer or the rover radio is behind.

The ladder starts at the configured rate, quality, and size. Frame rate drops
first, then JPEG quality, then the frame is scaled. The camera stays open at
the configured size. A quiet link climbs back one step at a time.
"""

import threading
import time

# Each list is best-first. A configured value above the first entry is kept,
# and entries above the configured value are skipped.
FPS_STEPS = (30, 15, 10, 5)
QUALITY_STEPS = (40, 25, 15)
SCALE_STEPS = (1.0, 0.75, 0.5)

# Worse than this, the rover radio counts as slow. Better than this, it counts
# as quick. Between the two, the radio does not move the ladder.
RADIO_SLOW_DBM = -75.0
RADIO_FAST_DBM = -60.0


def _even(value):
    value = int(round(value))
    if value < 2:
        return 2
    if value % 2:
        return value - 1
    return value


def _down_from(preferred, steps):
    """preferred, then each later step that is strictly lower."""
    ordered = [int(round(float(preferred)))]
    for value in steps:
        value = int(value)
        if value < ordered[-1]:
            ordered.append(value)
    return ordered


def _sizes(width, height):
    found = [(_even(width), _even(height))]
    for factor in SCALE_STEPS[1:]:
        size = (_even(width * factor), _even(height * factor))
        if size[0] < found[-1][0] and size[1] < found[-1][1]:
            found.append(size)
    return found


def build_ladder(fps, quality, width, height):
    """Best stream first. Nothing here is larger than the configured picture."""
    rates = _down_from(max(1, fps), FPS_STEPS)
    qualities = _down_from(min(100, max(1, quality)), QUALITY_STEPS)
    sizes = _sizes(max(1, width), max(1, height))
    ladder = []
    for rate in rates:
        ladder.append((rate, qualities[0], sizes[0][0], sizes[0][1]))
    for level in qualities[1:]:
        ladder.append((rates[-1], level, sizes[0][0], sizes[0][1]))
    for width, height in sizes[1:]:
        ladder.append((rates[-1], qualities[-1], width, height))
    return tuple(ladder)


def parse_wifi_signal(text):
    """Worst signal in dBm from /proc/net/wireless, or None."""
    worst = None
    for line in text.splitlines():
        parts = line.split()
        if len(parts) < 4 or not parts[0].endswith(":"):
            continue
        try:
            level = float(parts[3])
        except ValueError:
            continue
        if level >= 0.0:
            continue
        if worst is None or level < worst:
            worst = level
    return worst


def wifi_signal_dbm(path="/proc/net/wireless"):
    """Worst dBm on the host radios, or None when the file is missing."""
    try:
        with open(path, encoding="utf-8", errors="replace") as handle:
            return parse_wifi_signal(handle.read())
    except OSError:
        return None


class StreamPace:
    """One shared ladder. The slowest send, or a weak rover radio, steps it down."""

    def __init__(self, fps, quality, width, height, slow_need=2, fast_need=8, idle_sec=2.0):
        self.ladder = build_ladder(fps, quality, width, height)
        self._index = 0
        self._slow = 0
        self._fast = 0
        self._slow_need = int(slow_need)
        self._fast_need = int(fast_need)
        self._idle_sec = float(idle_sec)
        self._idle_since = None
        self._tokens = 0
        self._open = {}
        self._finished = []
        self._lock = threading.Lock()

    def current(self):
        """fps, jpeg quality, width, height."""
        with self._lock:
            return self.ladder[self._index]

    def text(self):
        fps, quality, width, height = self.current()
        return f"{width}x{height} q{quality} {fps}fps"

    def begin_send(self):
        """Start timing one client write. The budget is the current frame interval."""
        with self._lock:
            self._tokens += 1
            token = self._tokens
            fps = self.ladder[self._index][0]
            self._open[token] = (time.monotonic(), 1.0 / fps)
            return token

    def end_send(self, token, now=None):
        if now is None:
            now = time.monotonic()
        with self._lock:
            started = self._open.pop(token, None)
            if started is None:
                return
            began, budget = started
            self._finished.append((now - began, budget))

    def note_send(self, duration, budget):
        """Record one finished write. Tests use this instead of begin and end."""
        with self._lock:
            self._finished.append((float(duration), float(budget)))

    def decide(self, radio_dbm=None, now=None):
        """Apply the sends finished since the last call. Returns the current step."""
        if now is None:
            now = time.monotonic()
        with self._lock:
            return self._decide(radio_dbm, now)

    def _decide(self, radio_dbm, now):
        finished = self._finished
        self._finished = []
        open_sends = list(self._open.values())
        http_slow = any(duration > budget for duration, budget in finished) or any(
            now - began > budget for began, budget in open_sends
        )
        http_fast = (
            bool(finished)
            and not open_sends
            and all(duration < budget * 0.5 for duration, budget in finished)
            and not http_slow
        )
        radio_slow = radio_dbm is not None and radio_dbm <= RADIO_SLOW_DBM
        radio_fast = radio_dbm is not None and radio_dbm >= RADIO_FAST_DBM
        idle = not finished and not open_sends
        if idle:
            if self._idle_since is None:
                self._idle_since = now
            idle_up = (now - self._idle_since) >= self._idle_sec and (
                radio_dbm is None or radio_fast
            )
        else:
            self._idle_since = None
            idle_up = False
        down = http_slow or radio_slow
        up = (not down) and (
            (http_fast and (radio_dbm is None or radio_fast)) or idle_up
        )
        if down:
            self._fast = 0
            self._slow += 1
            if self._slow >= self._slow_need and self._index < len(self.ladder) - 1:
                self._index += 1
                self._slow = 0
        elif up:
            self._slow = 0
            self._fast += 1
            if self._fast >= self._fast_need and self._index > 0:
                self._index -= 1
                self._fast = 0
        else:
            self._slow = 0
            self._fast = 0
        return self.ladder[self._index]
