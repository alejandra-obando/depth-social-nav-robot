"""Cliente del canal de control con robot_core: recibe STATE y envía CMD / EVENT.

Reconecta solo. Nunca encola comandos: sin conexión se descartan.
"""
from __future__ import annotations

import json
import os
import socket
import threading
import time

import protocolo as p

SILENCIO_S = 1.5       # sin STATE (llegan a 20 Hz) se reconecta


class ClienteControl:
    def __init__(self, ip: str, puerto: int = p.PUERTO_CONTROL, grabar: str | None = None,
                 al_estado=None):
        self.ip, self.puerto = ip, puerto
        self._al_estado = al_estado            # se llama con cada STATE, aunque no llegue video
        self._lock = threading.Lock()
        self._envio = threading.Lock()
        self._sock: socket.socket | None = None
        self._estado: dict | None = None
        self._t_estado = 0.0
        self._odom: list = []                 # muestras recibidas desde la última lectura
        self._parar = threading.Event()
        self._grab = None
        if grabar:
            os.makedirs(grabar, exist_ok=True)
            self._grab = open(os.path.join(grabar, "state.jsonl"), "a", buffering=1)
        self._hilo = threading.Thread(target=self._bucle, daemon=True)

    def iniciar(self):
        self._hilo.start()
        return self

    def estado(self) -> tuple[dict | None, float]:
        """(último STATE, segundos desde que llegó). Su "odom" acumula todo lo recibido desde la
        llamada anterior, para no perder muestras entre cuadros."""
        with self._lock:
            if self._estado is None:
                return None, float("inf")
            e = dict(self._estado)
            e["odom"], self._odom = self._odom, []
            return e, time.monotonic() - self._t_estado

    def enviar_cmd(self, vx: float, w: float, t_captura_ns: int, persona: dict | None = None) -> bool:
        return self._enviar(p.pack_cmd(vx, w, t_captura_ns, persona))

    def enviar_evento(self, evento: str, t_captura_ns: int, datos: dict | None = None) -> bool:
        return self._enviar(p.pack_event(evento, t_captura_ns, datos))

    def cerrar(self):
        self._parar.set()
        self._cortar(self._sock)
        if self._hilo.is_alive():
            self._hilo.join(timeout=3)
        if self._grab:
            self._grab.close()

    # ------------------------------------------------------------------
    def _enviar(self, mensaje: bytes) -> bool:
        s = self._sock
        if s is None:
            return False
        try:
            with self._envio:
                s.sendall(mensaje)
            return True
        except OSError:
            self._cortar(s)       # un mensaje a medias rompe el encuadre: reconectar
            return False

    @staticmethod
    def _cortar(s):
        if s is not None:
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass

    def _bucle(self):
        while not self._parar.is_set():
            s = None
            try:
                s = socket.create_connection((self.ip, self.puerto), timeout=1.0)
                s.settimeout(SILENCIO_S)
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self._sock = s
                while not self._parar.is_set():
                    tipo, payload = p.leer_mensaje(s)
                    if tipo != p.STATE:
                        continue
                    e = p.unpack_state(payload)
                    with self._lock:
                        self._estado, self._t_estado = e, time.monotonic()
                        self._odom.extend(e["odom"])
                        del self._odom[:-400]
                    if self._al_estado:
                        self._al_estado(e)
                    if self._grab:
                        self._grab.write(json.dumps({"t_recv_ns": time.monotonic_ns(), "estado": e}) + "\n")
            except (OSError, ConnectionError, p.ProtocoloError):
                pass
            finally:
                self._sock = None
                if s is not None:
                    s.close()
            self._parar.wait(0.5)
