"""robot_core without ROS: odometry of a unicycle that obeys the cmd. To test everything on the PC."""
from __future__ import annotations

import math
import threading
import time

from .app import PERIOD, Robot


class SimLoop:
    def __init__(self, robot: Robot):
        self.robot = robot
        self.x = self.y = self.yaw = 0.0
        self.cmd = (0.0, 0.0)
        self._stop = threading.Event()

    def pose(self) -> tuple[float, float, float]:
        return self.x, self.y, self.yaw

    def stop(self) -> None:
        self._stop.set()

    def run(self, duration: float | None = None) -> None:
        t0 = previous = time.monotonic()
        nxt = t0
        while not self._stop.is_set() and (duration is None or time.monotonic() - t0 < duration):
            now = time.monotonic()
            dt, previous = now - previous, now
            v, w = self.cmd
            self.yaw += w * dt
            self.x += v * math.cos(self.yaw) * dt
            self.y += v * math.sin(self.yaw) * dt
            t_ns = time.monotonic_ns()
            self.robot.odom(t_ns, self.x, self.y, math.atan2(math.sin(self.yaw), math.cos(self.yaw)))
            self.cmd = self.robot.step(t_ns)
            nxt = max(nxt + PERIOD, time.monotonic() - PERIOD)
            time.sleep(max(0.0, nxt - time.monotonic()))
