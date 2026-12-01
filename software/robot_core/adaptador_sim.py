"""robot_core sin ROS: odometría de un uniciclo que obedece el cmd. Para probar todo en el PC."""
from __future__ import annotations

import math
import threading
import time

from .app import PERIODO, Robot


class BucleSimulado:
    def __init__(self, robot: Robot):
        self.robot = robot
        self.x = self.y = self.yaw = 0.0
        self.cmd = (0.0, 0.0)
        self._parar = threading.Event()

    def pose(self) -> tuple[float, float, float]:
        return self.x, self.y, self.yaw

    def parar(self) -> None:
        self._parar.set()

    def correr(self, duracion: float | None = None) -> None:
        t0 = anterior = time.monotonic()
        siguiente = t0
        while not self._parar.is_set() and (duracion is None or time.monotonic() - t0 < duracion):
            ahora = time.monotonic()
            dt, anterior = ahora - anterior, ahora
            v, w = self.cmd
            self.yaw += w * dt
            self.x += v * math.cos(self.yaw) * dt
            self.y += v * math.sin(self.yaw) * dt
            t_ns = time.monotonic_ns()
            self.robot.odom(t_ns, self.x, self.y, math.atan2(math.sin(self.yaw), math.cos(self.yaw)))
            self.cmd = self.robot.paso(t_ns)
            siguiente = max(siguiente + PERIODO, time.monotonic() - PERIODO)
            time.sleep(max(0.0, siguiente - time.monotonic()))
