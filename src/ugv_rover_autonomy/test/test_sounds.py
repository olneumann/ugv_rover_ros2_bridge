import os

from ugv_rover_autonomy.sounds import CUES, SoundPlayer


class _Proc:
    def __init__(self):
        self.ended = False

    def poll(self):
        return 0 if self.ended else None

    def terminate(self):
        self.ended = True


def test_each_follow_cue_executes_its_mp3(tmp_path=None):
    import tempfile

    with tempfile.TemporaryDirectory() as root:
        started = []

        def spawn(path):
            started.append(path)
            return _Proc()

        for name in CUES.values():
            with open(os.path.join(root, name), "wb") as handle:
                handle.write(b"mp3")
        player = SoundPlayer(root, spawn=spawn)
        assert player.play("person_detected").endswith("person_detected.mp3")
        assert player.play("person_running").endswith("person_running.mp3")
        assert player.play("person_lost").endswith("person_lost.mp3")
        assert player.play("rover_detected").endswith("rover_detected.mp3")
        assert player.play(None) is None
        assert player.play("other") is None
        assert len(started) == 4


def test_a_new_clip_stops_the_one_still_playing():
    import tempfile

    with tempfile.TemporaryDirectory() as root:
        path = os.path.join(root, "person_detected.mp3")
        with open(path, "wb") as handle:
            handle.write(b"mp3")
        first = _Proc()
        second = _Proc()
        procs = [first, second]
        player = SoundPlayer(root, spawn=lambda _path: procs.pop(0))
        player.play("person_detected")
        player.play("person_detected")
        assert first.ended is True
        assert second.ended is False


def test_the_template_clips_are_in_the_package():
    folder = os.path.join(os.path.dirname(__file__), "..", "ugv_rover_autonomy", "sounds")
    for name in CUES.values():
        path = os.path.join(folder, name)
        assert os.path.isfile(path), name
        assert os.path.getsize(path) > 32
