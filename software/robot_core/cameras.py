"""Client of the cam_streamer Unix socket: sends CAM_SELECT according to the FSM and receives DEPTH.

Depth is always read (otherwise the streamer gets stuck) and only the latest frame is kept.
"""
from __future__ import annotations

import logging
import socket
import threading
import time

from . import protocol as p
from .core.navigation import Depth

log = logging.getLogger("robot_core")
SOCKET_PATH = "/tmp/cam_streamer.sock"


class StreamerClient:
    def __init__(self, path: str = SOCKET_PATH):
        self.path = path
        self._lock = threading.Lock()
        self._sock: socket.socket | None = None
        self._sel: bytes | None = None
        self._depth: Depth | None = None
        self._stop = threading.Event()
        threading.Thread(target=self._loop, daemon=True).start()

    def select(self, mask: int, fps_d415: int, fps_c270: int) -> None:
        """Called every tick; it only sends when the selection changes (and on reconnect)."""
        msg = p.pack_cam_select(mask, fps_d415, fps_c270)
        with self._lock:
            if msg == self._sel:
                return
            self._sel = msg
            self._push()

    def depth(self) -> Depth | None:
        """New depth frame since the previous call, or None."""
        with self._lock:
            d, self._depth = self._depth, None
        return d

    def close(self) -> None:
        self._stop.set()
        with self._lock:
            if self._sock:
                try:
                    self._sock.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass

    def _push(self):
        if self._sock and self._sel:
            try:
                self._sock.sendall(self._sel)
            except OSError:
                pass

    def _loop(self):
        warned = False
        while not self._stop.is_set():
            s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            try:
                s.connect(self.path)
                with self._lock:
                    self._sock = s
                    self._push()
                log.info("connected to cam_streamer")
                warned = False
                while not self._stop.is_set():
                    kind, payload = p.read_message(s)
                    if kind == p.DEPTH:
                        t, w, h, scale, data = p.unpack_depth(payload)
                        with self._lock:
                            self._depth = Depth(t, w, h, scale, data)
            except (OSError, ConnectionError, p.ProtocolError) as e:
                if not warned and not self._stop.is_set():
                    log.warning("no cam_streamer (%s): %s", self.path, e)
                    warned = True
            finally:
                with self._lock:
                    self._sock = None
                s.close()
            time.sleep(1.0)
