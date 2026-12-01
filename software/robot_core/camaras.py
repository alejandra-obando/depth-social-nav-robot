"""Cliente del socket Unix de cam_streamer: envía CAM_SELECT según la FSM y recibe DEPTH.

La profundidad se lee siempre (si no, el streamer se atasca) y se guarda solo la última.
"""
from __future__ import annotations

import logging
import socket
import threading
import time

from . import protocolo as p
from .core.navegacion import Profundidad

log = logging.getLogger("robot_core")
RUTA = "/tmp/cam_streamer.sock"


class ClienteStreamer:
    def __init__(self, ruta: str = RUTA):
        self.ruta = ruta
        self._lock = threading.Lock()
        self._sock: socket.socket | None = None
        self._sel: bytes | None = None
        self._prof: Profundidad | None = None
        self._parar = threading.Event()
        threading.Thread(target=self._bucle, daemon=True).start()

    def seleccionar(self, mask: int, fps_d415: int, fps_c270: int) -> None:
        """Se llama en cada tick; solo envía cuando cambia (y al reconectar)."""
        msg = p.pack_cam_select(mask, fps_d415, fps_c270)
        with self._lock:
            if msg == self._sel:
                return
            self._sel = msg
            self._mandar()

    def profundidad(self) -> Profundidad | None:
        """Cuadro de profundidad nuevo desde la llamada anterior, o None."""
        with self._lock:
            d, self._prof = self._prof, None
        return d

    def cerrar(self) -> None:
        self._parar.set()
        with self._lock:
            if self._sock:
                try:
                    self._sock.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass

    def _mandar(self):
        if self._sock and self._sel:
            try:
                self._sock.sendall(self._sel)
            except OSError:
                pass

    def _bucle(self):
        avisado = False
        while not self._parar.is_set():
            s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            try:
                s.connect(self.ruta)
                with self._lock:
                    self._sock = s
                    self._mandar()
                log.info("conectado a cam_streamer")
                avisado = False
                while not self._parar.is_set():
                    tipo, payload = p.leer_mensaje(s)
                    if tipo == p.DEPTH:
                        t, w, h, escala, datos = p.unpack_depth(payload)
                        with self._lock:
                            self._prof = Profundidad(t, w, h, escala, datos)
            except (OSError, ConnectionError, p.ProtocoloError) as e:
                if not avisado and not self._parar.is_set():
                    log.warning("sin cam_streamer (%s): %s", self.ruta, e)
                    avisado = True
            finally:
                with self._lock:
                    self._sock = None
                s.close()
            time.sleep(1.0)
