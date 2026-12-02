"""Depth recording for the point-cloud video (robot_core/cloud_recorder.py)."""
import json
import os
import struct
import threading
import time

from robot_core.core.state import Pose
from robot_core.core.navigation import Scan, Depth
from robot_core.cloud_recorder import CloudRecorder, read


def _depth(t, w=8, h=4, v=1000):
    return Depth(t, w, h, 0.001, struct.pack(f"<{w * h}H", *([v] * (w * h))))


def test_round_trip(tmp_path):
    g = CloudRecorder(str(tmp_path))
    scan = Scan(1, -1.0, 0.5, 0.05, 12.0, (1.0, float("inf"), 2.5))
    g.save(_depth(10), Pose(1, 1.5, -0.25, 0.3), "FOLLOW", scan)
    g.save(_depth(20, v=2000), Pose(2, 1.6, -0.2, 0.31), "GUIDE", None)
    g.save(_depth(30), None, "GUIDE")                  # no odometry: not saved
    g.close()
    regs = list(read(os.path.join(g.folder, "cloud.bin")))
    assert [r["t_ns"] for r in regs] == [10, 20] and g.saved == 2
    r = regs[0]
    assert (r["width"], r["height"], r["state"]) == (8, 4, "FOLLOW")
    assert abs(r["x"] - 1.5) < 1e-9 and abs(r["yaw"] - 0.3) < 1e-9
    assert struct.unpack("<3f", r["ranges"])[2] == 2.5 and r["increment"] == 0.5
    assert regs[1]["ranges"] == b"" and struct.unpack("<H", regs[1]["data"][:2])[0] == 2000
    assert json.load(open(os.path.join(g.folder, "info.json")))["hfov_deg"] == 65.0


def test_record_cut_in_half_is_ignored(tmp_path):
    g = CloudRecorder(str(tmp_path))
    for t in range(3):
        g.save(_depth(t), Pose(t, 0, 0, 0), "FOLLOW")
    g.close()
    path = os.path.join(g.folder, "cloud.bin")
    with open(path, "r+b") as f:
        f.truncate(os.path.getsize(path) - 7)             # the Pi was switched off in the middle of a frame
    assert len(list(read(path))) == 2


def test_never_blocks_the_tick_if_the_disk_falls_behind(tmp_path, monkeypatch):
    """With the writer thread stuck, save() returns at once and drops what does not fit."""
    g = CloudRecorder(str(tmp_path), queue_len=2)
    jam = threading.Event()
    import robot_core.cloud_recorder as cr
    real = cr.pack
    monkeypatch.setattr(cr, "pack", lambda *a: (jam.wait(), real(*a))[1])
    t0 = time.perf_counter()
    for t in range(50):
        g.save(_depth(t), Pose(t, 0, 0, 0), "FOLLOW")
    assert time.perf_counter() - t0 < 0.05
    assert g.dropped >= 47
    jam.set()
    g.close()
    assert g.saved + g.dropped == 50


def test_robot_passes_the_depth_to_the_recorder(tmp_path):
    from robot_core.app import Robot

    class Server:
        def received(self):
            return []

        def publish(self, b):
            pass

        def close(self):
            pass

    class Voice:
        def say(self, v):
            pass

    class Cameras:
        def __init__(self):
            self.frames = [_depth(5)]

        def depth(self):
            return self.frames.pop() if self.frames else None

        def select(self, *a):
            pass

        def close(self):
            pass

    g = CloudRecorder(str(tmp_path))
    robot = Robot(Server(), Voice(), Cameras(), cloud=g)
    robot.odom(1, 0.5, 0.0, 0.0)
    robot.step(2)
    robot.step(3)                                        # no new frame: nothing is recorded again
    robot.close()
    regs = list(read(os.path.join(g.folder, "cloud.bin")))
    assert len(regs) == 1 and abs(regs[0]["x"] - 0.5) < 1e-9
