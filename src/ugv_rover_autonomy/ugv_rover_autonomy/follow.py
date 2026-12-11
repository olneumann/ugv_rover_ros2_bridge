"""Keep about 1 m from one person, using the width of the box in the picture.

The camera is a pinhole. A person of a known width fills
``person_width * focal_px / distance`` pixels. Several people means one box
is chosen at random and kept for ``follow_period_sec``. A box that grows
fast enough is someone running in, and the rover turns around and the lights
flash.
"""

import math
import os
from dataclasses import dataclass, replace


@dataclass(frozen=True)
class FollowConfig:
    """Distances are metres. Angles are radians. Times are seconds."""

    target_m: float = 1.0
    band_m: float = 0.12
    person_width_m: float = 0.45
    hfov_deg: float = 62.0
    follow_period_sec: float = 12.0
    lost_sec: float = 0.6
    lin_gain: float = 0.35
    lin_max: float = 0.25
    lin_back: float = 0.08
    yaw_gain: float = 0.9
    yaw_max: float = 0.7
    run_toward_mps: float = 1.2
    run_window_sec: float = 0.5
    min_drop_m: float = 0.35
    evade_yaw: float = 1.2
    evade_cooldown_sec: float = 4.0
    max_distance_m: float = 6.0


@dataclass(frozen=True)
class Person:
    id: int
    x: int
    y: int
    w: int
    h: int
    cx: float
    cy: float
    distance_m: float


def focal_px(width, hfov_deg):
    """Pixel focal length for a pinhole camera of this horizontal field of view."""
    half = math.radians(float(hfov_deg)) / 2.0
    return (float(width) / 2.0) / math.tan(half)


def distance_m(box_w, focal, person_width_m):
    """Range from the width of one person-shaped box. None when the box is empty."""
    if box_w < 1 or focal <= 0 or person_width_m <= 0:
        return None
    return float(person_width_m) * float(focal) / float(box_w)


def config_from_env(env=None):
    """FollowConfig from the container environment. Missing keys keep the defaults."""
    env = os.environ if env is None else env
    base = FollowConfig()

    def number(key, default):
        raw = env.get(key)
        if raw is None or str(raw).strip() == "":
            return default
        return type(default)(raw)

    return FollowConfig(
        target_m=number("TARGET_DISTANCE_M", base.target_m),
        band_m=number("FOLLOW_BAND_M", base.band_m),
        person_width_m=number("PERSON_WIDTH_M", base.person_width_m),
        hfov_deg=number("CAMERA_HFOV_DEG", base.hfov_deg),
        follow_period_sec=number("FOLLOW_PERIOD_SEC", base.follow_period_sec),
        lost_sec=number("FOLLOW_LOST_SEC", base.lost_sec),
        lin_gain=number("FOLLOW_LIN_GAIN", base.lin_gain),
        lin_max=number("FOLLOW_LIN_MAX", base.lin_max),
        lin_back=number("FOLLOW_LIN_BACK", base.lin_back),
        yaw_gain=number("FOLLOW_YAW_GAIN", base.yaw_gain),
        yaw_max=number("FOLLOW_YAW_MAX", base.yaw_max),
        run_toward_mps=number("RUN_TOWARD_MPS", base.run_toward_mps),
        run_window_sec=number("RUN_WINDOW_SEC", base.run_window_sec),
        min_drop_m=number("RUN_MIN_DROP_M", base.min_drop_m),
        evade_yaw=number("EVADE_YAW", base.evade_yaw),
        evade_cooldown_sec=number("EVADE_COOLDOWN_SEC", base.evade_cooldown_sec),
        max_distance_m=number("FOLLOW_MAX_DISTANCE_M", base.max_distance_m),
    )


def match_tracks(previous, people, next_id, gate):
    """Give each box the id of the nearest previous box, or a fresh id."""
    unused = set(range(len(people)))
    paired = []
    for old in previous:
        best = None
        best_d = gate
        for index in unused:
            person = people[index]
            dist = math.hypot(person.cx - old.cx, person.cy - old.cy)
            if dist < best_d:
                best = index
                best_d = dist
        if best is None:
            continue
        unused.remove(best)
        paired.append(replace(people[best], id=old.id))
    fresh = []
    for index in sorted(unused):
        fresh.append(replace(people[index], id=next_id))
        next_id += 1
    return paired + fresh, next_id


class Follower:
    """One locked person, a spin when someone runs in, and the twist to publish."""

    def __init__(self, config=None, rng=None):
        import random

        self.cfg = config if config is not None else FollowConfig()
        self.rng = random.Random() if rng is None else rng
        self.lock_id = None
        self.lock_until = 0.0
        self.seen_at = None
        self._tracks = []
        self._next_id = 1
        self._history = {}
        self._last = None
        self._evading = False
        self._spin_left = 0.0
        self.cooldown_until = 0.0
        self._phase = ""

    def step(self, boxes, frame_w, frame_h, now):
        """boxes are dicts with x, y, w, h in the picture. now is monotonic seconds."""
        del frame_h
        now = float(now)
        dt = 0.0 if self._last is None else max(0.0, now - self._last)
        self._last = now
        people = self._measure(boxes, frame_w)
        gate = max(40.0, 0.2 * float(frame_w))
        ordered = self._tracks
        if self.lock_id is not None:
            ordered = sorted(ordered, key=lambda person: person.id != self.lock_id)
        people, self._next_id = match_tracks(ordered, people, self._next_id, gate)
        self._tracks = people
        if self._evading:
            return self._mark(self._spin(dt, now, people))
        self._remember(people, now)
        if self._charging(now):
            self._begin_evade()
            return self._mark(self._spin(dt, now, people))
        return self._mark(self._follow(people, frame_w, now))

    def _measure(self, boxes, frame_w):
        focal = focal_px(frame_w, self.cfg.hfov_deg)
        people = []
        for box in boxes or []:
            width = int(box["w"])
            dist = distance_m(width, focal, self.cfg.person_width_m)
            if dist is None or dist > self.cfg.max_distance_m:
                continue
            x = int(box["x"])
            y = int(box["y"])
            height = int(box["h"])
            people.append(
                Person(
                    id=0,
                    x=x,
                    y=y,
                    w=width,
                    h=height,
                    cx=x + width / 2.0,
                    cy=y + height / 2.0,
                    distance_m=dist,
                )
            )
        return people

    def _remember(self, people, now):
        live = set()
        for person in people:
            live.add(person.id)
            hist = self._history.setdefault(person.id, [])
            hist.append((now, person.distance_m))
            cutoff = now - 1.0
            self._history[person.id] = [item for item in hist if item[0] >= cutoff]
        for key in list(self._history):
            if key not in live:
                del self._history[key]

    def _charging(self, now):
        if now < self.cooldown_until:
            return False
        window = float(self.cfg.run_window_sec)
        for hist in self._history.values():
            recent = [item for item in hist if now - item[0] <= window]
            if len(recent) < 2:
                continue
            span = recent[-1][0] - recent[0][0]
            drop = recent[0][1] - recent[-1][1]
            if span < 0.25 or drop < self.cfg.min_drop_m:
                continue
            if drop / span >= self.cfg.run_toward_mps:
                return True
        return False

    def _begin_evade(self):
        self._evading = True
        self._spin_left = math.pi
        self.lock_id = None
        self.seen_at = None
        self._history.clear()

    def _spin(self, dt, now, people):
        yaw = float(self.cfg.evade_yaw)
        self._spin_left -= yaw * dt
        if self._spin_left <= 0.0:
            self._evading = False
            self.cooldown_until = now + float(self.cfg.evade_cooldown_sec)
            self._tracks = []
            return _pack(0.0, 0.0, 0, "idle", people, None)
        flash = 255 if int(now * 4) % 2 == 0 else 0
        return _pack(0.0, yaw, flash, "evade", people, None)

    def _follow(self, people, frame_w, now):
        by_id = {person.id: person for person in people}
        ids = list(by_id)
        if self.lock_id in by_id and now < self.lock_until:
            self.seen_at = now
            chosen = by_id[self.lock_id]
        elif self.lock_id in by_id:
            self.seen_at = now
            if len(ids) == 1:
                self.lock_until = now + float(self.cfg.follow_period_sec)
                chosen = by_id[self.lock_id]
            else:
                chosen = self._pick(by_id, exclude=self.lock_id, now=now)
        elif (
            self.lock_id is not None
            and self.seen_at is not None
            and now - self.seen_at < float(self.cfg.lost_sec)
        ):
            return _pack(0.0, 0.0, None, "search", people, self.lock_id)
        elif not ids:
            self.lock_id = None
            return _pack(0.0, 0.0, None, "idle", people, None)
        else:
            chosen = self._pick(by_id, exclude=None, now=now)
        linear, yaw = self._drive(chosen, frame_w)
        return _pack(linear, yaw, None, "follow", people, self.lock_id)

    def _mark(self, result):
        """One clip name on the step the situation changes, then none."""
        state = result["state"]
        sound = None
        if state == "follow" and self._phase != "follow":
            sound = "person_detected"
        elif state == "evade" and self._phase != "evade":
            sound = "person_running"
        elif state in ("search", "idle") and self._phase == "follow":
            sound = "person_lost"
        self._phase = state
        result["sound"] = sound
        return result

    def _pick(self, by_id, exclude, now):
        pool = [ident for ident in by_id if ident != exclude] or list(by_id)
        self.lock_id = self.rng.choice(pool)
        self.lock_until = now + float(self.cfg.follow_period_sec)
        self.seen_at = now
        return by_id[self.lock_id]

    def _drive(self, person, frame_w):
        half = float(frame_w) / 2.0
        err = 0.0 if half <= 0 else (person.cx - half) / half
        err = max(-1.0, min(1.0, err))
        yaw = max(-self.cfg.yaw_max, min(self.cfg.yaw_max, -err * self.cfg.yaw_gain))
        gap = person.distance_m - self.cfg.target_m
        if abs(gap) <= self.cfg.band_m:
            linear = 0.0
        elif gap > 0:
            linear = min(self.cfg.lin_max, gap * self.cfg.lin_gain)
        else:
            linear = max(-self.cfg.lin_back, gap * self.cfg.lin_gain)
        if abs(err) > 0.45:
            linear *= 0.3
        return linear, yaw


def _pack(linear, yaw, lights, state, people, locked):
    return {
        "linear_x": float(linear),
        "angular_z": float(yaw),
        "lights": lights,
        "state": state,
        "locked": locked,
        "persons": [
            {
                "id": person.id,
                "x": person.x,
                "y": person.y,
                "w": person.w,
                "h": person.h,
                "distance_m": round(person.distance_m, 3),
            }
            for person in people
        ],
    }
