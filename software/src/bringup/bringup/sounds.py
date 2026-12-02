"""What the speaker says, and the beeps used when a phrase has no recording.

One alert per event of the exam plan.  The phrases are spoken from WAV files in
``voice_dir`` (speaker_node parameter, default ~/.config/social_nav/voice): make them
with espeak-ng (``ros2 run bringup make_voice``) or record your own with the same
names (``aplay``-compatible WAV).  A missing file falls back to the beep below.
"""

import struct
import wave
from pathlib import Path

import numpy as np

RATE = 22050

# alert -> phrase (Spanish, as in the exam plan).
PHRASES = {
    "start": "Ya estoy listo, te sigo",                           # "I'm ready, I'll follow you": phase 1 starts (back tag first seen)
    "obstacle": "Cuidado. Obstáculo",                            # "Careful. Obstacle": VFH slows the robot down
    "lost": "Espera. No veo",                                    # "Wait. I can't see": LOST (repeated)
    "found": "Te encontré",                                      # "Found you": LOST -> FOLLOW, WAIT_PERSON -> GUIDE
    "aside": "Llegamos a la esquina. Hazte a un lado, por favor",  # "We reached the corner. Please step aside": far corner recognised
    "corner": "Fase uno completa. Ahora te guío de regreso",     # "Phase one complete. Now I'll guide you back": end-of-phase signal
    "guide": "Sígueme",                                          # "Follow me": phase 2 starts (chest tag seen)
    "wait": "Te espero",                                         # "I'll wait for you": WAIT_PERSON (repeated)
    "done": "Llegamos. Fin del recorrido",                       # "We arrived. End of the route": start corner reached
}

# Fallback beeps: each a list of (frequency [Hz], duration [s]); frequency 0 is silence.
SOUNDS = {
    "start": [(523, 0.15), (784, 0.15)],
    "obstacle": [(330, 0.3)],
    "lost": [(440, 0.15), (0, 0.1), (440, 0.15)],
    "found": [(784, 0.15), (1047, 0.15)],
    "aside": [(659, 0.15), (523, 0.15)],
    "corner": [(523, 0.25), (659, 0.25), (784, 0.5)],
    "guide": [(523, 0.15), (784, 0.15)],
    "wait": [(660, 0.2)],
    "done": [(880, 1.0)],
}


def samples(notes, volume=0.6):
    out = []
    for f, d in notes:
        t = np.arange(int(RATE * d)) / RATE
        tone = np.sin(2 * np.pi * f * t) if f > 0 else np.zeros_like(t)
        # 10 ms fade in and out, so the beeps do not click.
        n = min(len(t) // 2, int(0.01 * RATE))
        if n:
            ramp = np.linspace(0, 1, n)
            tone[:n] *= ramp
            tone[-n:] *= ramp[::-1]
        out.append(tone)
    return (np.concatenate(out) * volume * 32767).astype(np.int16)


def write_wav(path, notes):
    s = samples(notes)
    with wave.open(str(path), "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(RATE)
        w.writeframes(struct.pack(f"<{len(s)}h", *s))
    return Path(path)


def write_all(folder):
    """Write one WAV per sound into ``folder``; returns {name: path}."""
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    return {name: write_wav(folder / f"{name}.wav", notes) for name, notes in SOUNDS.items()}


def make_voice(folder, espeak="espeak-ng", voice="es-419", speed=140, only_missing=False):
    """Write one spoken WAV per phrase with espeak-ng; returns {name: path} of the files written.
    ``only_missing``: keep the WAVs already there (e.g. recordings of your own)."""
    import subprocess
    folder = Path(folder).expanduser()
    folder.mkdir(parents=True, exist_ok=True)
    out = {}
    for name, text in PHRASES.items():
        path = folder / f"{name}.wav"
        if only_missing and path.exists():
            continue
        out[name] = path
        subprocess.run([espeak, "-v", voice, "-s", str(speed), "-w", str(out[name]), text], check=True)
    return out


def main():
    import argparse
    ap = argparse.ArgumentParser(description="Make the spoken phrases with espeak-ng.")
    ap.add_argument("folder", nargs="?", default="~/.config/social_nav/voice")
    ap.add_argument("--voice", default="es-419", help="espeak-ng voice (es-419: Latin American Spanish)")
    ap.add_argument("--missing", action="store_true", help="only the phrases without a WAV yet")
    a = ap.parse_args()
    for name, path in make_voice(a.folder, voice=a.voice, only_missing=a.missing).items():
        print(f"{name:9s} {path}  \"{PHRASES[name]}\"")


if __name__ == "__main__":
    main()
