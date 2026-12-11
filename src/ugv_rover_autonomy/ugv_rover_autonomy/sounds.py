"""Play one clip. Replace the mp3 files in sounds/.

Follow uses person_detected, person_running, and person_lost. The light
toggle buttons use rover_detected, played by the bridge.
"""

import os
import subprocess

CUES = {
    "person_detected": "person_detected.mp3",
    "person_running": "person_running.mp3",
    "person_lost": "person_lost.mp3",
    "rover_detected": "rover_detected.mp3",
}


class SoundPlayer:
    """Start mpg123 for a cue. A new cue stops the one that is still playing."""

    def __init__(self, directory=None, spawn=None):
        self.directory = directory or os.path.join(os.path.dirname(__file__), "sounds")
        self._spawn = spawn or spawn_mpg123
        self._proc = None

    def play(self, cue):
        name = CUES.get(str(cue or ""))
        if not name:
            return None
        path = os.path.join(self.directory, name)
        if not os.path.isfile(path):
            return None
        self.stop()
        self._proc = self._spawn(path)
        return path

    def stop(self):
        proc = self._proc
        self._proc = None
        if proc is not None and proc.poll() is None:
            proc.terminate()


def spawn_mpg123(path):
    """Play one file on the rover speakers. None when mpg123 is not installed."""
    try:
        return subprocess.Popen(
            ["mpg123", "-q", path],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
    except FileNotFoundError:
        return None
