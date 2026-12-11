import math
import random

from ugv_rover_autonomy.follow import (
    FollowConfig,
    Follower,
    config_from_env,
    distance_m,
    focal_px,
    match_tracks,
)
from ugv_rover_autonomy.follow import Person


def _focal():
    return focal_px(640, 62.0)


def _box(distance, cx, height=200):
    width = int(round(0.45 * _focal() / distance))
    return {"x": int(cx - width / 2), "y": 40, "w": width, "h": height}


def _follower(**kwargs):
    cfg = FollowConfig(**kwargs)
    return Follower(cfg, rng=random.Random(0)), cfg


def test_one_metre_is_the_width_of_the_assumed_person():
    focal = _focal()
    width = 0.45 * focal / 1.0
    assert abs(distance_m(width, focal, 0.45) - 1.0) < 1e-6
    assert distance_m(0, focal, 0.45) is None


def test_a_person_at_one_metre_in_the_middle_holds_still():
    follow, _cfg = _follower()
    box = _box(1.0, 320)
    result = follow.step([box], 640, 480, 0.0)
    assert result["state"] == "follow"
    assert abs(result["linear_x"]) < 0.02
    assert abs(result["angular_z"]) < 0.02
    assert result["lights"] is None
    assert result["locked"] == result["persons"][0]["id"]


def test_a_far_person_on_the_left_is_approached_and_turned_toward():
    follow, _cfg = _follower()
    result = follow.step([_box(2.5, 120)], 640, 480, 0.0)
    assert result["linear_x"] > 0.0
    assert result["angular_z"] > 0.0


def test_a_person_closer_than_one_metre_backs_away():
    follow, _cfg = _follower()
    result = follow.step([_box(0.5, 320)], 640, 480, 0.0)
    assert result["linear_x"] < 0.0
    assert abs(result["angular_z"]) < 0.05


def test_two_people_stay_locked_until_the_period_ends():
    follow, _cfg = _follower(follow_period_sec=10.0)
    left = _box(2.0, 160)
    right = _box(2.0, 480)
    first = follow.step([left, right], 640, 480, 0.0)
    locked = first["locked"]
    later = follow.step([right, left], 640, 480, 9.0)
    assert later["locked"] == locked
    assert later["state"] == "follow"
    switched = follow.step([left, right], 640, 480, 10.0)
    assert switched["locked"] != locked
    assert switched["state"] == "follow"


def test_one_person_is_kept_after_the_period():
    follow, _cfg = _follower(follow_period_sec=5.0)
    first = follow.step([_box(2.0, 320)], 640, 480, 0.0)
    again = follow.step([_box(2.0, 330)], 640, 480, 6.0)
    assert again["locked"] == first["locked"]


def test_finding_a_person_plays_once():
    follow, _cfg = _follower()
    first = follow.step([_box(2.0, 320)], 640, 480, 0.0)
    second = follow.step([_box(2.0, 320)], 640, 480, 0.2)
    assert first["sound"] == "person_detected"
    assert second["sound"] is None


def test_losing_the_followed_person_plays_once():
    follow, _cfg = _follower(lost_sec=0.6)
    follow.step([_box(2.0, 320)], 640, 480, 0.0)
    gone = follow.step([], 640, 480, 0.2)
    still = follow.step([], 640, 480, 0.4)
    assert gone["state"] == "search"
    assert gone["sound"] == "person_lost"
    assert still["sound"] is None
    back = follow.step([_box(2.0, 320)], 640, 480, 1.2)
    assert back["state"] == "follow"
    assert back["sound"] == "person_detected"


def test_a_lost_person_is_held_briefly_then_dropped():
    follow, _cfg = _follower(lost_sec=0.6)
    first = follow.step([_box(2.0, 320)], 640, 480, 0.0)
    missing = follow.step([], 640, 480, 0.4)
    assert missing["state"] == "search"
    assert missing["locked"] == first["locked"]
    assert missing["linear_x"] == 0.0
    idle = follow.step([], 640, 480, 1.2)
    assert idle["state"] == "idle"
    assert idle["locked"] is None


def test_someone_running_in_turns_the_rover_around_and_flashes():
    follow, cfg = _follower()
    distance = 3.0
    now = 0.0
    triggered = None
    for _ in range(6):
        result = follow.step([_box(distance, 320)], 640, 480, now)
        if result["state"] == "evade":
            triggered = result
            break
        distance -= 0.3
        now += 0.2
    assert triggered is not None
    assert triggered["sound"] == "person_running"
    assert triggered["linear_x"] == 0.0
    assert triggered["angular_z"] == cfg.evade_yaw
    assert triggered["lights"] in (0, 255)
    turned = 0.0
    result = triggered
    continued = None
    while result["state"] == "evade" and turned < 10.0:
        now += 0.5
        turned += 0.5
        result = follow.step([_box(1.2, 320)], 640, 480, now)
        if continued is None:
            continued = result
    assert continued["sound"] is None
    assert result["state"] == "idle"
    assert result["lights"] == 0
    assert result["linear_x"] == 0.0
    assert turned * cfg.evade_yaw >= math.pi - cfg.evade_yaw


def test_a_slow_closure_is_not_a_run():
    follow, _cfg = _follower()
    distance = 3.0
    now = 0.0
    states = []
    for _ in range(8):
        states.append(follow.step([_box(distance, 320)], 640, 480, now)["state"])
        distance -= 0.05
        now += 0.2
    assert states == ["follow"] * len(states)


def test_ids_follow_the_same_person_when_the_boxes_swap_order():
    previous = [
        Person(id=3, x=100, y=40, w=80, h=180, cx=140, cy=130, distance_m=2.0),
        Person(id=7, x=400, y=40, w=80, h=180, cx=440, cy=130, distance_m=2.0),
    ]
    swapped = [
        Person(id=0, x=400, y=42, w=80, h=180, cx=440, cy=132, distance_m=2.0),
        Person(id=0, x=110, y=42, w=80, h=180, cx=150, cy=132, distance_m=2.0),
    ]
    paired, nxt = match_tracks(previous, swapped, next_id=8, gate=80)
    by_cx = {round(person.cx): person.id for person in paired}
    assert by_cx[440] == 7
    assert by_cx[150] == 3
    assert nxt == 8


def test_env_overrides_the_lock_period():
    cfg = config_from_env({"FOLLOW_PERIOD_SEC": "4", "TARGET_DISTANCE_M": "1.5"})
    assert cfg.follow_period_sec == 4.0
    assert cfg.target_m == 1.5
    assert cfg.person_width_m == FollowConfig().person_width_m
