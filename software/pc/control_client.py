"""Client of the control channel with robot_core: receives STATE and sends CMD / EVENT.

Reconnects by itself. Never queues commands: without a connection they are dropped.
"""
from __future__ import annotations

import json
import os
import socket
import threading
import time

import protocol as p

SILENCE_S = 1.5        # without STATE (they arrive at 20 Hz) it reconnects


class ControlClient:
    def __init__(self, ip: str, port: int = p.CONTROL_PORT, record: str | None = None,
                 on_state=None):
        self.ip, self.port = ip, port
        self._on_state = on_state              # called with every STATE, even if no video arrives
        self._lock = threading.Lock()
        self._send_lock = threading.Lock()
        self._sock: socket.socket | None = None
        self._state: dict | None = None
        self._t_state = 0.0
        self._odom: list = []                 # samples received since the last read
        self._stop = threading.Event()
        self._rec = None
        if record:
            os.makedirs(record, exist_ok=True)
            self._rec = open(os.path.join(record, "state.jsonl"), "a", buffering=1)
        self._thread = threading.Thread(target=self._loop, daemon=True)

    def start(self):
        self._thread.start()
        return self

    def state(self) -> tuple[dict | None, float]:
        """(last STATE, seconds since it arrived). Its "odom" accumulates everything received since the
        previous call, so that no samples are lost between frames."""
        with self._lock:
            if self._state is None:
                return None, float("inf")
            e = dict(self._state)
            e["odom"], self._odom = self._odom, []
            return e, time.monotonic() - self._t_state

    def send_cmd(self, vx: float, w: float, t_capture_ns: int, person: dict | None = None) -> bool:
        return self._send(p.pack_cmd(vx, w, t_capture_ns, person))

    def send_event(self, event: str, t_capture_ns: int, data: dict | None = None) -> bool:
        return self._send(p.pack_event(event, t_capture_ns, data))

    def close(self):
        self._stop.set()
        self._cut(self._sock)
        if self._thread.is_alive():
            self._thread.join(timeout=3)
        if self._rec:
            self._rec.close()

    # ------------------------------------------------------------------
    def _send(self, message: bytes) -> bool:
        s = self._sock
        if s is None:
            return False
        try:
            with self._send_lock:
                s.sendall(message)
            return True
        except OSError:
            self._cut(s)          # a half-sent message breaks the framing: reconnect
            return False

    @staticmethod
    def _cut(s):
        if s is not None:
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass

    def _loop(self):
        while not self._stop.is_set():
            s = None
            try:
                s = socket.create_connection((self.ip, self.port), timeout=1.0)
                s.settimeout(SILENCE_S)
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self._sock = s
                while not self._stop.is_set():
                    kind, payload = p.read_message(s)
                    if kind != p.STATE:
                        continue
                    e = p.unpack_state(payload)
                    with self._lock:
                        self._state, self._t_state = e, time.monotonic()
                        self._odom.extend(e["odom"])
                        del self._odom[:-400]
                    if self._on_state:
                        self._on_state(e)
                    if self._rec:
                        self._rec.write(json.dumps({"t_recv_ns": time.monotonic_ns(), "state": e}) + "\n")
            except (OSError, ConnectionError, p.ProtocolError):
                pass
            finally:
                self._sock = None
                if s is not None:
                    s.close()
            self._stop.wait(0.5)
