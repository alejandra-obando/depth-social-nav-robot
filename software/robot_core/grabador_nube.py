"""Graba la profundidad cruda de la D415 + la pose y el LiDAR del momento, para armar después
(en el PC, pc/video_nube.py) un video con la nube de puntos del recorrido.

Pensado para no estorbar al lazo de 20 Hz:
  - `guardar` solo mete referencias en una cola corta y vuelve (no copia ni comprime);
  - un hilo aparte escribe a disco; si se atrasa, el cuadro se descarta (se cuenta en `descartados`);
  - sin numpy ni compresión: 424x240x2 B = 203 KB por cuadro, ~1,2 MB/s a 6 fps.

Archivo `nube.bin`: registros seguidos, cada uno
  cabecera  "<4sqHHf3d16sHff"  = b"NUB1", t_ns, ancho, alto, escala, x, y, yaw, estado FSM,
                                  n_rangos, angulo_min, incremento        (pose en odom, LiDAR en base_laser)
  datos     ancho*alto uint16 (Z16 crudo)  +  n_rangos float32 (rangos del LiDAR, inf = sin eco)
y `info.json` con el montaje de la D415 y del LiDAR y la intrínseca nominal de la profundidad.
"""
from __future__ import annotations

import json
import logging
import math
import os
import queue
import struct
import threading
import time

log = logging.getLogger("robot_core")

MAGIA = b"NUB1"
CABECERA = struct.Struct("<4sqHHf3d16sHff")

# Montaje (software/src/bringup/config/social_nav.yaml: front_camera) y LiDAR (navegacion_social.py).
# La profundidad Z16 424x240 de la D415 no viene con intrínseca en el protocolo: se usa la nominal
# del fabricante (campo de visión 65° x 40°).
INFO = {
    "v": 1,
    "camara": {"x": 0.163, "y": 0.0, "z": 0.098, "yaw": 0.0, "pitch": 0.007},
    "hfov_deg": 65.0, "vfov_deg": 40.0,
    "laser": {"x": 0.089, "yaw": -math.pi / 2},
}


class GrabadorNube:
    def __init__(self, base: str, cada: int = 1, cola: int = 6):
        self.carpeta = os.path.join(os.path.expanduser(base), time.strftime("nube_%m%d_%H%M%S"))
        os.makedirs(self.carpeta, exist_ok=True)
        with open(os.path.join(self.carpeta, "info.json"), "w") as f:
            json.dump(INFO, f, indent=1)
        self.cada = max(1, cada)
        self._n = 0
        self.guardados = self.descartados = 0
        self._cola: queue.Queue = queue.Queue(maxsize=cola)
        self._hilo = threading.Thread(target=self._escribir, daemon=True, name="grabador_nube")
        self._hilo.start()
        log.info("grabando la nube en %s", self.carpeta)

    def guardar(self, prof, pose, estado: str, scan=None) -> None:
        """Se llama desde el tick con cada cuadro de profundidad nuevo. Nunca bloquea."""
        self._n += 1
        if pose is None or (self._n - 1) % self.cada:
            return
        try:
            self._cola.put_nowait((prof, pose, estado, scan))
        except queue.Full:
            self.descartados += 1

    def cerrar(self) -> None:
        try:
            self._cola.put(None, timeout=1.0)
        except queue.Full:
            pass
        self._hilo.join(timeout=5.0)
        log.info("nube: %d cuadros guardados, %d descartados (%s)", self.guardados, self.descartados,
                 self.carpeta)

    def _escribir(self):
        with open(os.path.join(self.carpeta, "nube.bin"), "wb", buffering=1 << 20) as f:
            while True:
                item = self._cola.get()
                if item is None:
                    break
                try:
                    f.write(empaquetar(*item))
                    self.guardados += 1
                except Exception as e:          # disco lleno, etc.: deja de grabar, el robot sigue
                    log.warning("nube: no se pudo escribir (%s); se deja de grabar", e)
                    break


def empaquetar(prof, pose, estado: str, scan=None) -> bytes:
    rangos = list(scan.rangos) if scan is not None else []
    cab = CABECERA.pack(MAGIA, prof.t_ns, prof.ancho, prof.alto, prof.escala, pose.x, pose.y, pose.yaw,
                        estado.encode()[:16], len(rangos),
                        scan.angulo_min if scan is not None else 0.0,
                        scan.incremento if scan is not None else 0.0)
    return cab + bytes(prof.datos) + struct.pack(f"<{len(rangos)}f", *rangos)


def leer(ruta: str):
    """Itera los registros de nube.bin: dict con t_ns, ancho, alto, escala, x, y, yaw, estado,
    angulo_min, incremento, datos (bytes Z16) y rangos (bytes float32). Para pc/video_nube.py."""
    with open(ruta, "rb") as f:
        while True:
            cab = f.read(CABECERA.size)
            if len(cab) < CABECERA.size:
                return
            magia, t, w, h, esc, x, y, yaw, est, n, a0, inc = CABECERA.unpack(cab)
            if magia != MAGIA:
                raise ValueError("nube.bin dañado")
            datos = f.read(w * h * 2)
            rangos = f.read(4 * n)
            if len(datos) < w * h * 2 or len(rangos) < 4 * n:
                return                          # último registro a medias (se cortó la grabación)
            yield {"t_ns": t, "ancho": w, "alto": h, "escala": esc, "x": x, "y": y, "yaw": yaw,
                   "estado": est.rstrip(b"\0").decode(), "angulo_min": a0, "incremento": inc,
                   "datos": datos, "rangos": rangos}
