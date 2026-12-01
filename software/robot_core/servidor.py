"""Servidor TCP de control (docs/arquitectura_v2.md §4): STATE hacia el PC, CMD y EVENT desde el PC.

Un solo cliente: una conexión nueva reemplaza a la anterior. Solo se envía el STATE más reciente
(si el socket está ocupado, el viejo se descarta). Los mensajes recibidos quedan en una cola que
el lazo principal vacía en cada tick, con el instante de llegada.
"""
from __future__ import annotations

import logging
import queue
import socket
import struct
import threading
import time

from . import protocolo as p

log = logging.getLogger("robot_core")
LEN_MAX_ENTRADA = 64 * 1024


class ServidorControl:
    def __init__(self, puerto: int = p.PUERTO_CONTROL, host: str = "0.0.0.0"):
        self._srv = socket.socket()
        self._srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._srv.bind((host, puerto))
        self._srv.listen(2)
        self.puerto = self._srv.getsockname()[1]
        self._cola: queue.Queue = queue.Queue(maxsize=200)
        self._cv = threading.Condition()
        self._cli: socket.socket | None = None
        self._salida: bytes | None = None
        self._parar = False
        for f in (self._aceptar, self._enviar):
            threading.Thread(target=f, daemon=True).start()

    def publicar(self, mensaje: bytes) -> None:
        with self._cv:
            if self._cli is not None:
                self._salida = mensaje
                self._cv.notify_all()

    def recibidos(self) -> list[tuple[int, bytes, int]]:
        """[(tipo, payload, t_rx_ns)] desde la llamada anterior."""
        out = []
        while True:
            try:
                out.append(self._cola.get_nowait())
            except queue.Empty:
                return out

    def cerrar(self) -> None:
        self._parar = True
        for s in (self._srv, self._cli):
            if s is not None:
                self._cortar(s)
        with self._cv:
            self._cv.notify_all()

    # ------------------------------------------------------------------
    def _aceptar(self):
        while not self._parar:
            try:
                s, direccion = self._srv.accept()
            except OSError:
                if self._parar:
                    return
                time.sleep(0.2)
                continue
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 32 * 1024)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_SNDTIMEO, struct.pack("ll", 1, 0))
            with self._cv:
                viejo, self._cli, self._salida = self._cli, s, None
            if viejo is not None:
                self._cortar(viejo)
            log.info("PC conectado al control: %s", direccion[0])
            threading.Thread(target=self._leer, args=(s,), daemon=True).start()

    def _leer(self, s):
        try:
            while not self._parar and s is self._cli:
                tipo, payload = p.leer_mensaje(s, LEN_MAX_ENTRADA)
                item = (tipo, payload, time.monotonic_ns())
                try:
                    self._cola.put_nowait(item)
                except queue.Full:           # el lazo está atascado: se descarta el más viejo
                    try:
                        self._cola.get_nowait()
                    except queue.Empty:
                        pass
                    self._cola.put_nowait(item)
        except (OSError, ConnectionError, p.ProtocoloError) as e:
            if not self._parar and s is self._cli:
                log.warning("control: %s", e)
        self._soltar(s)

    def _enviar(self):
        while not self._parar:
            with self._cv:
                self._cv.wait_for(lambda: self._salida is not None or self._parar)
                s, msg, self._salida = self._cli, self._salida, None
            if s is None or msg is None:
                continue
            try:
                s.sendall(msg)
            except OSError:
                self._soltar(s)

    def _soltar(self, s):
        with self._cv:
            actual = s is self._cli
            if actual:
                self._cli = None
        self._cortar(s)
        if actual and not self._parar:
            log.info("PC desconectado del control")

    @staticmethod
    def _cortar(s):
        try:
            s.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        s.close()
