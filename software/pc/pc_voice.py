"""The FSM phrases are played on the PC: a speaker on the Pi overloads its USB and the cameras,
the LiDAR and the base drop out.

In every STATE the robot sends its latest phrases as [number, name] (robot_core/app.py).
"""
import shutil
import subprocess
import sys
from pathlib import Path

from tracking import HERE

sys.path.append(str(HERE.parent))      # robot_core.voice: the file names and the phrases
from robot_core.voice import LEGACY_FILES, PHRASES  # noqa: E402

FOLDER = HERE / "voice"                 # scripts/run_test.sh copies it from the Pi
_LEGACY_OF = {new: old for old, new in LEGACY_FILES.items()}


class Speaker:
    """aplay on the PC's default audio output. Does not block."""

    def __init__(self, folder: Path = FOLDER):
        self.folder = folder
        self.player = shutil.which("aplay")
        self._proc: subprocess.Popen | None = None
        missing = [f for f, *_ in PHRASES.values() if self._path(f) is None]
        if missing:
            print(f"warning: audio files missing in {folder}: {', '.join(missing)}", flush=True)
        if self.player is None:
            print("warning: aplay not found: the phrases will not be played", flush=True)

    def _path(self, file: str) -> Path | None:
        """The wav, or its old Spanish-named copy if only that one exists."""
        for name in (file, _LEGACY_OF.get(file)):
            if name and (self.folder / name).is_file():
                return self.folder / name
        return None

    def say(self, name: str) -> None:
        """A new phrase cuts the one being played."""
        if name not in PHRASES:
            return
        path = self._path(PHRASES[name][0])
        if self.player is None or path is None:
            return
        self.stop()
        self._proc = subprocess.Popen([self.player, "-q", str(path)])

    def stop(self) -> None:
        if self._proc is not None and self._proc.poll() is None:
            self._proc.terminate()
        self._proc = None


class PCVoice:
    def __init__(self, speaker=None):
        self.speaker = speaker or Speaker()
        self._last = 0

    def hear(self, state: dict) -> None:
        """Says the newest phrase of the STATE if it has not been said yet."""
        voices = state.get("voices")
        if not voices:
            return
        n, name = voices[-1]
        if n == self._last:
            return
        self._last = n               # a smaller number means robot_core restarted
        phrase = PHRASES.get(name)
        print(f"voice: {phrase[1] if phrase else name}" + (f"  ({phrase[2]})" if phrase else ""), flush=True)
        self.speaker.say(name)

    def stop(self) -> None:
        self.speaker.stop()
