#!/usr/bin/env python3
"""Receiver of the cam_streamer video channel.

Usage:  video_receiver.py <ip> [--port 5600] [--show] [--record DIR]

Apparent latency: the Pi and PC clocks are not synchronised, so what is measured is
(t_arrival_pc - t_capture_pi) minus the minimum seen; that is, how much worse than the best case.
"""
import argparse
import json
import os
import socket
import threading
import time
from dataclasses import dataclass

import protocol as p

SILENCE_S = 1.5

# Recordings made before the code was translated to English use Spanish keys and values.
# read_jsonl() renames them, so old and new recordings replay the same way.
LEGACY_KEYS = {
    "archivo": "file", "t_captura_ns": "t_capture_ns", "estado": "state", "previo": "previous",
    "t_en_estado": "t_in_state", "congelado": "frozen", "autoridad": "authority", "persona": "person",
    "esquinas": "corners", "seguridad": "safety", "salud": "health", "cmd_final": "final_cmd",
    "voces": "voices", "edad": "age", "rol": "role", "predicha": "predicted", "inicio": "start",
    "lejana": "far", "inicio_vista": "start_seen", "lejana_vista": "far_seen", "ultima": "last",
    "fase": "phase", "modo": "mode", "motivo": "reason", "edad_cmd": "cmd_age", "edad_odom": "odom_age",
    "edad_scan": "scan_age", "edad_profundidad": "depth_age", "edad_navegacion": "nav_age",
    "latencia_ms": "latency_ms", "enlace_caido": "link_down", "origen": "source",
    "evento": "event", "datos": "data",
}
LEGACY_VALUES = {
    "BLOQUEADO_DINAMICO": "DYNAMIC_BLOCKED", "SEGUIMIENTO": "TRACKING", "NAVEGACION": "NAVIGATION",
    "persona_espalda": "person_back", "persona_pecho": "person_chest",
    "esquina_inicio": "start_corner", "esquina_lejana": "far_corner",
}


def from_legacy(x):
    """Renames the Spanish keys (and the few Spanish enum values) of an old recording."""
    if isinstance(x, dict):
        return {LEGACY_KEYS.get(k, k): from_legacy(v) for k, v in x.items()}
    if isinstance(x, list):
        return [from_legacy(v) for v in x]
    if isinstance(x, str):
        return LEGACY_VALUES.get(x, x)
    return x


def decode(jpeg: bytes):
    """JPEG -> grey image, the same live and when replaying a recording."""
    import cv2
    import numpy as np
    return cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_GRAYSCALE)


def read_jsonl(path):
    """Records of a recording's .jsonl (legacy keys translated); stops at a truncated last line."""
    with open(path) as f:
        for line in f:
            if line.strip():
                try:
                    yield from_legacy(json.loads(line))
                except json.JSONDecodeError:
                    return


@dataclass
class Frame:
    cam_id: int
    frame_id: int
    t_capture_ns: int
    t_recv_ns: int
    jpeg: bytes
    image: object = None  # grey ndarray, decoded on demand


class VideoReceiver:
    """TCP client with reconnection. Only keeps the last frame received."""

    def __init__(self, ip: str, port: int = p.VIDEO_PORT, record: str | None = None):
        self.ip, self.port = ip, port
        self.hello: dict | None = None
        self._cv = threading.Condition()
        self._last: Frame | None = None
        self._delivered = True
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._sock: socket.socket | None = None
        self._min_off: int | None = None
        # statistics (window)
        self._n = 0
        self._bytes = 0
        self._lat_ms = 0.0
        self._t_stats = time.monotonic()
        self._sel: bytes | None = None  # last CAM_SELECT, resent on reconnect
        self._rec = None
        if record:
            os.makedirs(record, exist_ok=True)
            self._dir = record
            self._rec = open(os.path.join(record, "frames.jsonl"), "a", buffering=1)

    def start(self):
        self._thread.start()
        return self

    def select_camera(self, mask: int, fps_d415: int, fps_c270: int):
        """Asks the streamer which cameras to send (bit0 = D415, bit1 = C270) and at what fps.
        Used by PC tools (calibration); in operation robot_core decides it."""
        self._sel = p.pack_cam_select(mask, fps_d415, fps_c270)
        s = self._sock
        if s:
            try:
                s.sendall(self._sel)
            except OSError:
                pass

    def close(self):
        self._stop.set()
        if self._sock:
            try:
                self._sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        self._thread.join(timeout=3)
        if self._rec:
            self._rec.close()

    def last_frame(self, timeout: float | None = None) -> Frame | None:
        """Most recent frame not yet delivered (the old ones are dropped); only that one is decoded.
        Waits up to `timeout` s (None = forever, 0 = no wait). None if there is no new one."""
        with self._cv:
            self._cv.wait_for(lambda: not self._delivered or self._stop.is_set(), timeout)
            if self._delivered:
                return None
            c, self._delivered = self._last, True
        if c.image is None:
            c.image = decode(c.jpeg)
        return c

    def stats(self) -> dict:
        """fps, mean kB and mean apparent latency since the previous call."""
        now = time.monotonic()
        dt = max(now - self._t_stats, 1e-9)
        n = self._n
        r = {"fps": n / dt, "kb_mean": (self._bytes / n / 1024) if n else 0.0,
             "lat_ms": (self._lat_ms / n) if n else 0.0}
        self._n, self._bytes, self._lat_ms, self._t_stats = 0, 0, 0.0, now
        return r

    # ------------------------------------------------------------------
    def _loop(self):
        while not self._stop.is_set():
            try:
                s = socket.create_connection((self.ip, self.port), timeout=2)
                # Without data for this long it reconnects: after a WiFi cut the robot's FIN is
                # lost and an unbounded recv would hang forever.
                s.settimeout(SILENCE_S)
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self._sock = s
                self._min_off = None
                if self._sel:
                    s.sendall(self._sel)
                self._read(s)
            except (OSError, ConnectionError, p.ProtocolError):
                pass
            finally:
                if self._sock:
                    self._sock.close()
                    self._sock = None
            self._stop.wait(0.5)

    def _read(self, s):
        while not self._stop.is_set():
            kind, payload = p.read_message(s)
            t_recv = time.monotonic_ns()
            if kind == p.HELLO:
                self.hello = p.unpack_hello(payload)
                if self._rec:
                    with open(os.path.join(self._dir, "hello.json"), "w") as f:
                        json.dump(self.hello, f)
            elif kind == p.FRAME:
                f = p.unpack_frame(payload)
                c = Frame(f.cam_id, f.frame_id, f.t_capture_ns, t_recv, f.jpeg)
                off = t_recv - f.t_capture_ns
                if self._min_off is None or off < self._min_off:
                    self._min_off = off
                self._n += 1
                self._bytes += len(f.jpeg)
                self._lat_ms += (off - self._min_off) / 1e6
                if self._rec:
                    self._save(c)
                with self._cv:
                    self._last, self._delivered = c, False
                    self._cv.notify_all()

    def _save(self, c: Frame):
        name = f"cam{c.cam_id}_{c.frame_id:08d}.jpg"
        with open(os.path.join(self._dir, name), "wb") as f:
            f.write(c.jpeg)
        self._rec.write(json.dumps({
            "file": name, "cam_id": c.cam_id, "frame_id": c.frame_id,
            "t_capture_ns": c.t_capture_ns, "t_recv_ns": c.t_recv_ns, "bytes": len(c.jpeg)}) + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("ip")
    ap.add_argument("--port", type=int, default=p.VIDEO_PORT)
    ap.add_argument("--show", action="store_true", help="show with cv2.imshow (q to quit)")
    ap.add_argument("--record", metavar="DIR", help="save every raw FRAME (jpg + frames.jsonl)")
    a = ap.parse_args()
    rx = VideoReceiver(a.ip, a.port, a.record).start()
    last_log = time.monotonic()
    try:
        while True:
            c = rx.last_frame(timeout=0.2)
            if c is not None and a.show:
                import cv2
                cv2.imshow(f"cam{c.cam_id}", c.image)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
            if time.monotonic() - last_log >= 2.0:
                e = rx.stats()
                last_log = time.monotonic()
                print(f"{e['fps']:.1f} fps  {e['kb_mean']:.1f} kB/frame  "
                      f"apparent latency {e['lat_ms']:.1f} ms", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        rx.close()


if __name__ == "__main__":
    main()
