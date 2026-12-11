import os

from ugv_rover_bridge.clip import CUE, ClipPlayer


class _Proc:
    def __init__(self):
        self.ended = False

    def poll(self):
        return 0 if self.ended else None

    def terminate(self):
        self.ended = True


def test_the_light_button_plays_rover_detected(tmp_path=None):
    import tempfile

    with tempfile.TemporaryDirectory() as root:
        path = os.path.join(root, "rover_detected.mp3")
        with open(path, "wb") as handle:
            handle.write(b"mp3")
        started = []

        def spawn(clip):
            started.append(clip)
            return _Proc()

        player = ClipPlayer(path, spawn=spawn)
        assert player.play(CUE) == path
        assert player.play("person_detected") is None
        assert player.play(None) is None
        assert started == [path]


def test_a_second_press_stops_the_clip_still_playing():
    import tempfile

    with tempfile.TemporaryDirectory() as root:
        path = os.path.join(root, "rover_detected.mp3")
        with open(path, "wb") as handle:
            handle.write(b"mp3")
        first = _Proc()
        second = _Proc()
        procs = [first, second]
        player = ClipPlayer(path, spawn=lambda _path: procs.pop(0))
        player.play(CUE)
        player.play(CUE)
        assert first.ended is True
        assert second.ended is False


def test_a_missing_file_does_not_start_mpg123():
    started = []
    player = ClipPlayer("/tmp/ugv-missing-rover_detected.mp3", spawn=lambda path: started.append(path))
    assert player.play(CUE) is None
    assert started == []
