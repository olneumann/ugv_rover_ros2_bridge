from ugv_rover_camera.pace import StreamPace, build_ladder, parse_wifi_signal
from ugv_rover_camera.page import CameraPage


def test_ladder_drops_rate_then_quality_then_size():
    assert build_ladder(30, 40, 640, 480) == (
        (30, 40, 640, 480),
        (15, 40, 640, 480),
        (10, 40, 640, 480),
        (5, 40, 640, 480),
        (5, 25, 640, 480),
        (5, 15, 640, 480),
        (5, 15, 480, 360),
        (5, 15, 320, 240),
    )


def test_ladder_stays_under_a_smaller_configuration():
    assert build_ladder(10, 20, 320, 240) == (
        (10, 20, 320, 240),
        (5, 20, 320, 240),
        (5, 15, 320, 240),
        (5, 15, 240, 180),
        (5, 15, 160, 120),
    )


def test_a_slow_viewer_steps_down_and_a_fast_one_steps_up():
    pace = StreamPace(30, 40, 640, 480, slow_need=2, fast_need=8, idle_sec=2.0)
    assert pace.decide(now=0.0) == (30, 40, 640, 480)
    pace.note_send(0.2, 1.0 / 30)
    assert pace.decide(now=0.1) == (30, 40, 640, 480)
    pace.note_send(0.2, 1.0 / 30)
    assert pace.decide(now=0.2) == (15, 40, 640, 480)
    for _ in range(7):
        pace.note_send(0.01, 1.0 / 15)
        assert pace.decide(now=1.0) == (15, 40, 640, 480)
    pace.note_send(0.01, 1.0 / 15)
    assert pace.decide(now=1.1) == (30, 40, 640, 480)


def test_a_weak_radio_steps_down_and_holds_the_stream_down():
    pace = StreamPace(30, 40, 640, 480, slow_need=2, fast_need=8, idle_sec=2.0)
    pace.decide(radio_dbm=-80, now=0.0)
    assert pace.decide(radio_dbm=-80, now=0.1) == (15, 40, 640, 480)
    pace.note_send(0.001, 1.0)
    assert pace.decide(radio_dbm=-80, now=0.2)[0] == 15
    assert pace.decide(radio_dbm=-70, now=5.0) == (15, 40, 640, 480)


def test_nobody_watching_on_a_strong_radio_climbs_back():
    pace = StreamPace(30, 40, 640, 480, slow_need=1, fast_need=2, idle_sec=2.0)
    pace.note_send(1.0, 0.01)
    assert pace.decide(radio_dbm=-50, now=0.0) == (15, 40, 640, 480)
    assert pace.decide(radio_dbm=-50, now=1.0) == (15, 40, 640, 480)
    assert pace.decide(radio_dbm=-50, now=3.0) == (15, 40, 640, 480)
    assert pace.decide(radio_dbm=-50, now=3.1) == (30, 40, 640, 480)


def test_an_open_send_that_overruns_the_frame_steps_down():
    pace = StreamPace(30, 40, 640, 480, slow_need=1, fast_need=8, idle_sec=2.0)
    token = pace.begin_send()
    pace._open[token] = (0.0, 1.0 / 30)
    assert pace.decide(now=0.2) == (15, 40, 640, 480)
    pace.end_send(token, now=0.3)


def test_signal_text_uses_the_worst_dbm():
    text = """
Inter-| sta-|   Quality        |   Discarded packets               | Missed | WE
 face | tus | link level noise |  nwid  crypt   frag  retry   misc | beacon | 22
 wlan0: 0000   70.  -40.  -70.        0      0      0      0      0        0
 wlan1: 0000   10.  -82.  -90.        0      0      0      0      0        0
  eth0: 0000   50.   40.    0.        0      0      0      0      0        0
"""
    assert parse_wifi_signal(text) == -82.0
    assert parse_wifi_signal("no radios\n") is None


def test_status_shows_the_stream_step():
    pace = StreamPace(30, 40, 640, 480, slow_need=1, fast_need=8)
    page = CameraPage(0, "127.0.0.1", pace=pace)
    assert page.status_line() == "640x480 q40 30fps"
    page.set_note("camera closed")
    assert page.status_line() == "camera closed (640x480 q40 30fps)"
    pace.note_send(1.0, 0.01)
    pace.decide(now=0.0)
    assert page.status_line() == "camera closed (640x480 q40 15fps)"
