"""Voz del robot: frases en WAV reproducidas con aplay, como el speaker_node de la v1.

Las frases viven en ~/.config/social_nav/voice (se pueden grabar propias con el mismo nombre);
las que faltan se generan con espeak-ng. Altavoz: jack de 3.5 mm de la Pi.

Uso:  python3 -m robot_core.voz                 genera las que falten y sube el volumen de las flojas
      python3 -m robot_core.voz --probar        además las dice todas
"""
from __future__ import annotations

import argparse
import array
import logging
import shutil
import subprocess
import wave
from pathlib import Path

log = logging.getLogger("robot_core")

CARPETA = Path("~/.config/social_nav/voice")
DISPOSITIVO = "plughw:CARD=Headphones,DEV=0"

# nombre en la FSM -> (archivo, frase). start/found/corner se comparten con la v1.
FRASES = {
    "guiame": ("start.wav", "Guíame"),
    "encontrado": ("found.wav", "Te encontré"),
    "perdido": ("te_perdi.wav", "Te perdí, acércate por favor"),
    "lejos": ("mas_despacio.wav", "Más despacio, por favor"),
    "sin_conexion": ("sin_conexion.wav", "Sin conexión"),
    "esquina": ("corner.wav", "Fase uno completa. Ahora te guío de regreso"),
    "apartate": ("aside.wav", "Llegamos a la esquina. Hazte a un lado, por favor"),
    "ponte_detras": ("ponte_detras.wav", "Ponte detrás de mí, por favor"),
    "sigueme": ("guide.wav", "Sígueme"),
    "permiso": ("permiso.wav", "Permiso, por favor"),
    "fin": ("fin.wav", "Llegamos. Fin del recorrido"),
}
PICO = 32000          # muestra máxima (16 bits) a la que se suben las frases flojas


def generar(carpeta: Path | str = CARPETA, forzar: bool = False) -> list[Path]:
    carpeta = Path(carpeta).expanduser()
    carpeta.mkdir(parents=True, exist_ok=True)
    nuevos = []
    for archivo, frase in FRASES.values():
        ruta = carpeta / archivo
        if ruta.exists() and not forzar:
            continue
        subprocess.run(["espeak-ng", "-v", "es-419", "-s", "140", "-w", str(ruta), frase], check=True)
        nuevos.append(ruta)
    return nuevos


def normalizar(carpeta: Path | str = CARPETA) -> list[Path]:
    """Sube cada frase a todo el rango del WAV. La original queda en `originales/`."""
    carpeta = Path(carpeta).expanduser()
    cambiadas = []
    for archivo, _ in FRASES.values():
        ruta = carpeta / archivo
        if not ruta.is_file():
            continue
        with wave.open(str(ruta), "rb") as f:
            formato, datos = f.getparams(), f.readframes(f.getnframes())
        if formato.sampwidth != 2:
            continue
        muestras = array.array("h", datos)             # WAV es little-endian, como la Pi y el PC
        pico = max(map(abs, muestras), default=0)
        if not 0 < pico < 0.95 * PICO:
            continue
        original = carpeta / "originales" / archivo
        original.parent.mkdir(exist_ok=True)
        if not original.exists():
            shutil.copy2(ruta, original)
        subidas = array.array("h", (int(m * PICO / pico) for m in muestras))
        with wave.open(str(ruta), "wb") as f:
            f.setparams(formato)
            f.writeframes(subidas.tobytes())
        cambiadas.append(ruta)
    return cambiadas


class Voz:
    def __init__(self, carpeta: Path | str = CARPETA, dispositivo: str = DISPOSITIVO, activa: bool = True):
        self.carpeta = Path(carpeta).expanduser()
        self.dispositivo = dispositivo
        self.reproductor = shutil.which("aplay") if activa else None
        self._proc: subprocess.Popen | None = None
        if activa:
            try:
                generar(self.carpeta)
            except (OSError, subprocess.CalledProcessError) as e:
                log.error("no se pudieron generar las frases (espeak-ng): %s", e)
            if self.reproductor is None:
                log.error("aplay no encontrado: el robot no hablara")

    def decir(self, nombre: str) -> None:
        """No bloquea. Una frase nueva corta la que esté sonando."""
        if nombre not in FRASES:
            log.error("frase desconocida: %s", nombre)
            return
        archivo, frase = FRASES[nombre]
        log.info("voz: %s", frase)
        ruta = self.carpeta / archivo
        if self.reproductor is None or not ruta.is_file():
            return
        self.callar()
        cmd = [self.reproductor, "-q"] + (["-D", self.dispositivo] if self.dispositivo else []) + [str(ruta)]
        try:
            self._proc = subprocess.Popen(cmd)
        except OSError as e:
            log.error("aplay: %s", e)

    def callar(self) -> None:
        if self._proc is not None and self._proc.poll() is None:
            self._proc.terminate()
            try:
                self._proc.wait(timeout=0.1)     # libera la tarjeta antes de la siguiente frase
            except subprocess.TimeoutExpired:
                self._proc.kill()
        self._proc = None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("carpeta", nargs="?", default=str(CARPETA))
    ap.add_argument("--forzar", action="store_true", help="sobrescribe las frases existentes")
    ap.add_argument("--probar", action="store_true", help="dice todas las frases")
    ap.add_argument("--dispositivo", default=DISPOSITIVO)
    a = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    for ruta in generar(a.carpeta, a.forzar):
        print("generada", ruta)
    for ruta in normalizar(a.carpeta):
        print("subida de volumen", ruta)
    if a.probar:
        voz = Voz(a.carpeta, a.dispositivo)
        for nombre in FRASES:
            voz.decir(nombre)
            if voz._proc:
                voz._proc.wait()


if __name__ == "__main__":
    main()
