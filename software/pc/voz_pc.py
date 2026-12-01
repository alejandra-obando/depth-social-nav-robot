"""Las frases de la FSM suenan en el PC: el altavoz en la Pi le provoca sobrecorriente en el USB
y se caen las cámaras, el LiDAR y la base.

El robot manda en cada STATE sus últimas frases como [número, nombre] (robot_core/app.py).
"""
import shutil
import subprocess
import sys
from pathlib import Path

from seguimiento import AQUI

sys.path.append(str(AQUI.parent))      # robot_core.voz: los nombres de archivo y las frases
from robot_core.voz import FRASES  # noqa: E402

CARPETA = AQUI / "voz"                  # scripts/probar.sh la copia de la Pi


class Altavoz:
    """aplay en la salida de audio por defecto del PC. No bloquea."""

    def __init__(self, carpeta: Path = CARPETA):
        self.carpeta = carpeta
        self.reproductor = shutil.which("aplay")
        self._proc: subprocess.Popen | None = None
        faltan = [a for a, _ in FRASES.values() if not (carpeta / a).is_file()]
        if faltan:
            print(f"aviso: faltan audios en {carpeta}: {', '.join(faltan)}", flush=True)
        if self.reproductor is None:
            print("aviso: no está aplay: no sonarán las frases", flush=True)

    def decir(self, nombre: str) -> None:
        """Una frase nueva corta la que esté sonando."""
        if nombre not in FRASES:
            return
        ruta = self.carpeta / FRASES[nombre][0]
        if self.reproductor is None or not ruta.is_file():
            return
        self.callar()
        self._proc = subprocess.Popen([self.reproductor, "-q", str(ruta)])

    def callar(self) -> None:
        if self._proc is not None and self._proc.poll() is None:
            self._proc.terminate()
        self._proc = None


class VozPC:
    def __init__(self, altavoz=None):
        self.altavoz = altavoz or Altavoz()
        self._ultima = 0

    def oir(self, estado: dict) -> None:
        """Dice la frase más nueva del STATE si aún no se dijo."""
        voces = estado.get("voces")
        if not voces:
            return
        n, nombre = voces[-1]
        if n == self._ultima:
            return
        self._ultima = n             # un número menor significa que robot_core se reinició
        print(f"voz: {FRASES.get(nombre, (None, nombre))[1]}", flush=True)
        self.altavoz.decir(nombre)

    def callar(self) -> None:
        self.altavoz.callar()
