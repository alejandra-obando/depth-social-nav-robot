"""Records the raw D415 depth + the pose and the LiDAR scan of that moment, to build later
(on the PC, pc/cloud_video.py) a video with the point cloud of the run.

Designed not to get in the way of the 20 Hz loop:
  - `save` only puts references into a short queue and returns (no copy, no compression);
  - a separate thread writes to disk; if it falls behind, the frame is dropped (counted in `dropped`);
  - no numpy and no compression: 424x240x2 B = 203 KB per frame, ~1.2 MB/s at 6 fps.

File `cloud.bin`: consecutive records, each one
  header    "<4sqHHf3d16sHff"  = b"CLD1", t_ns, width, height, scale, x, y, yaw, FSM state,
                                  n_ranges, angle_min, increment        (pose in odom, LiDAR in base_laser)
  data      width*height uint16 (raw Z16)  +  n_ranges float32 (LiDAR ranges, inf = no echo)
and `info.json` with the D415 and LiDAR mounting and the nominal depth intrinsics.
Recordings made before the translation (`nube.bin`, magic b"NUB1") are read the same way.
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

MAGIC = b"CLD1"
LEGACY_MAGIC = b"NUB1"
HEADER = struct.Struct("<4sqHHf3d16sHff")

# Mounting (software/src/bringup/config/social_nav.yaml: front_camera) and LiDAR (social_navigation.py).
# The D415 424x240 Z16 depth does not come with intrinsics in the protocol: the manufacturer's nominal
# values are used (65° x 40° field of view).
INFO = {
    "v": 1,
    "camera": {"x": 0.163, "y": 0.0, "z": 0.098, "yaw": 0.0, "pitch": 0.007},
    "hfov_deg": 65.0, "vfov_deg": 40.0,
    "laser": {"x": 0.089, "yaw": -math.pi / 2},
}


class CloudRecorder:
    def __init__(self, base: str, every: int = 1, queue_len: int = 6):
        self.folder = os.path.join(os.path.expanduser(base), time.strftime("cloud_%m%d_%H%M%S"))
        os.makedirs(self.folder, exist_ok=True)
        with open(os.path.join(self.folder, "info.json"), "w") as f:
            json.dump(INFO, f, indent=1)
        self.every = max(1, every)
        self._n = 0
        self.saved = self.dropped = 0
        self._queue: queue.Queue = queue.Queue(maxsize=queue_len)
        self._thread = threading.Thread(target=self._write, daemon=True, name="cloud_recorder")
        self._thread.start()
        log.info("recording the cloud in %s", self.folder)

    def save(self, depth, pose, state: str, scan=None) -> None:
        """Called from the tick with every new depth frame. Never blocks."""
        self._n += 1
        if pose is None or (self._n - 1) % self.every:
            return
        try:
            self._queue.put_nowait((depth, pose, state, scan))
        except queue.Full:
            self.dropped += 1

    def close(self) -> None:
        try:
            self._queue.put(None, timeout=1.0)
        except queue.Full:
            pass
        self._thread.join(timeout=5.0)
        log.info("cloud: %d frames saved, %d dropped (%s)", self.saved, self.dropped, self.folder)

    def _write(self):
        with open(os.path.join(self.folder, "cloud.bin"), "wb", buffering=1 << 20) as f:
            while True:
                item = self._queue.get()
                if item is None:
                    break
                try:
                    f.write(pack(*item))
                    self.saved += 1
                except Exception as e:          # disk full, etc.: stops recording, the robot goes on
                    log.warning("cloud: could not write (%s); recording stops", e)
                    break


def pack(depth, pose, state: str, scan=None) -> bytes:
    ranges = list(scan.ranges) if scan is not None else []
    head = HEADER.pack(MAGIC, depth.t_ns, depth.width, depth.height, depth.scale, pose.x, pose.y, pose.yaw,
                       state.encode()[:16], len(ranges),
                       scan.angle_min if scan is not None else 0.0,
                       scan.increment if scan is not None else 0.0)
    return head + bytes(depth.data) + struct.pack(f"<{len(ranges)}f", *ranges)


def read(path: str):
    """Iterates the records of cloud.bin: dict with t_ns, width, height, scale, x, y, yaw, state,
    angle_min, increment, data (Z16 bytes) and ranges (float32 bytes). For pc/cloud_video.py."""
    with open(path, "rb") as f:
        while True:
            head = f.read(HEADER.size)
            if len(head) < HEADER.size:
                return
            magic, t, w, h, sc, x, y, yaw, st, n, a0, inc = HEADER.unpack(head)
            if magic not in (MAGIC, LEGACY_MAGIC):
                raise ValueError("damaged cloud.bin")
            data = f.read(w * h * 2)
            ranges = f.read(4 * n)
            if len(data) < w * h * 2 or len(ranges) < 4 * n:
                return                          # last record cut in half (the recording was interrupted)
            yield {"t_ns": t, "width": w, "height": h, "scale": sc, "x": x, "y": y, "yaw": yaw,
                   "state": _state_name(st.rstrip(b"\0").decode()), "angle_min": a0, "increment": inc,
                   "data": data, "ranges": ranges}


def _state_name(s: str) -> str:
    return "DYNAMIC_BLOCKED" if s.startswith("BLOQUEADO") else s
