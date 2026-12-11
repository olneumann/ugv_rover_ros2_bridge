"""Play rover_detected.mp3 when a light toggle arrives on /sound."""

import os
import subprocess

CUE = "rover_detected"


class ClipPlayer:
    """Start mpg123 for the light-button clip. A new play stops the one still going."""

    def __init__(self, path, spawn=None):
        self.path = path
        self._spawn = spawn or spawn_mpg123
        self._proc = None

    def play(self, cue):
        if str(cue or "") != CUE:
            return None
        if not os.path.isfile(self.path):
            return None
        self.stop()
        self._proc = self._spawn(self.path)
        return self.path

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
