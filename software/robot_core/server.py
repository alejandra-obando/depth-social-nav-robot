"""TCP control server (docs/architecture_v2.md §4): STATE to the PC, CMD and EVENT from the PC.

A single client: a new connection replaces the previous one. Only the most recent STATE is sent
(if the socket is busy, the old one is dropped). Received messages go into a queue that the main
loop empties every tick, with their arrival time.
"""
from __future__ import annotations

import logging
import queue
import socket
import struct
import threading
import time

from . import protocol as p

log = logging.getLogger("robot_core")
MAX_INPUT_LEN = 64 * 1024


class ControlServer:
    def __init__(self, port: int = p.CONTROL_PORT, host: str = "0.0.0.0"):
        self._srv = socket.socket()
        self._srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._srv.bind((host, port))
        self._srv.listen(2)
        self.port = self._srv.getsockname()[1]
        self._queue: queue.Queue = queue.Queue(maxsize=200)
        self._cv = threading.Condition()
        self._cli: socket.socket | None = None
        self._out: bytes | None = None
        self._stop = False
        for f in (self._accept, self._send):
            threading.Thread(target=f, daemon=True).start()

    def publish(self, message: bytes) -> None:
        with self._cv:
            if self._cli is not None:
                self._out = message
                self._cv.notify_all()

    def received(self) -> list[tuple[int, bytes, int]]:
        """[(type, payload, t_rx_ns)] since the previous call."""
        out = []
        while True:
            try:
                out.append(self._queue.get_nowait())
            except queue.Empty:
                return out

    def close(self) -> None:
        self._stop = True
        for s in (self._srv, self._cli):
            if s is not None:
                self._cut(s)
        with self._cv:
            self._cv.notify_all()

    # ------------------------------------------------------------------
    def _accept(self):
        while not self._stop:
            try:
                s, address = self._srv.accept()
            except OSError:
                if self._stop:
                    return
                time.sleep(0.2)
                continue
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 32 * 1024)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_SNDTIMEO, struct.pack("ll", 1, 0))
            with self._cv:
                old, self._cli, self._out = self._cli, s, None
            if old is not None:
                self._cut(old)
            log.info("PC connected to the control channel: %s", address[0])
            threading.Thread(target=self._read, args=(s,), daemon=True).start()

    def _read(self, s):
        try:
            while not self._stop and s is self._cli:
                kind, payload = p.read_message(s, MAX_INPUT_LEN)
                item = (kind, payload, time.monotonic_ns())
                try:
                    self._queue.put_nowait(item)
                except queue.Full:           # the loop is stuck: the oldest one is dropped
                    try:
                        self._queue.get_nowait()
                    except queue.Empty:
                        pass
                    self._queue.put_nowait(item)
        except (OSError, ConnectionError, p.ProtocolError) as e:
            if not self._stop and s is self._cli:
                log.warning("control: %s", e)
        self._release(s)

    def _send(self):
        while not self._stop:
            with self._cv:
                self._cv.wait_for(lambda: self._out is not None or self._stop)
                s, msg, self._out = self._cli, self._out, None
            if s is None or msg is None:
                continue
            try:
                s.sendall(msg)
            except OSError:
                self._release(s)

    def _release(self, s):
        with self._cv:
            current = s is self._cli
            if current:
                self._cli = None
        self._cut(s)
        if current and not self._stop:
            log.info("PC disconnected from the control channel")

    @staticmethod
    def _cut(s):
        try:
            s.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        s.close()
