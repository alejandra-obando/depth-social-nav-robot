"""Geometry and filters of the person tracking (docs/architecture_v2.md §8). numpy only, no I/O.

Frames: `odom` (fixed), `base_link` (x forward, y left) and camera (x right, z forward).
Times: the Pi's CLOCK_MONOTONIC in nanoseconds.
"""
from __future__ import annotations

import bisect
from dataclasses import dataclass

import numpy as np


def wrap(a: float) -> float:
    """Angle in (-pi, pi]."""
    return float(np.arctan2(np.sin(a), np.cos(a)))


def to_odom(pose, p) -> np.ndarray:
    """Point (x, y) in base_link -> odom, with the robot at pose = (x, y, yaw)."""
    px, py, yaw = pose
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([px + c * p[0] - s * p[1], py + s * p[0] + c * p[1]])


def to_robot(pose, p) -> np.ndarray:
    """Point (x, y) in odom -> base_link."""
    px, py, yaw = pose
    dx, dy = p[0] - px, p[1] - py
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([c * dx + s * dy, -s * dx + c * dy])


def polar(pose, p) -> tuple[float, float]:
    """(distance [m], bearing [rad], + left) of a point in odom seen from the robot."""
    r = to_robot(pose, p)
    return float(np.hypot(*r)), float(np.arctan2(r[1], r[0]))


@dataclass(frozen=True)
class CameraMount:
    """Camera pose in base_link: position [m], yaw (+ left) and pitch (+ up) [rad]."""
    x: float = 0.163
    y: float = 0.0
    yaw: float = 0.0
    pitch: float = 0.007

    def to_camera(self, p_base) -> tuple[float, float]:
        """Inverse of `to_base`: (x, y) in base_link -> (x_cam, z_cam)."""
        dx, dy = p_base[0] - self.x, p_base[1] - self.y
        c, s = np.cos(self.yaw), np.sin(self.yaw)
        return float(s * dx - c * dy), float((c * dx + s * dy) / np.cos(self.pitch))

    def to_base(self, x_cam: float, z_cam: float) -> np.ndarray:
        """Detection (x lateral + right, z depth) -> (x, y) in base_link, on the floor plane."""
        forward, left = z_cam * np.cos(self.pitch), -x_cam
        c, s = np.cos(self.yaw), np.sin(self.yaw)
        return np.array([self.x + c * forward - s * left, self.y + s * forward + c * left])


class OdomHistory:
    """Odometry poses accumulated from the STATE messages, to interpolate at the instant of each frame."""

    def __init__(self, keep_s: float = 5.0, extrapolate_s: float = 0.2, jump_m: float = 0.5):
        self.keep = int(keep_s * 1e9)
        self.extrapolate = int(extrapolate_s * 1e9)
        self.jump = jump_m
        self.resets = 0             # odometry or clock jumps: whoever uses it must forget the past
        self._t: list[int] = []
        self._p: list[tuple[float, float, float]] = []

    def __len__(self) -> int:
        return len(self._t)

    def clear(self) -> None:
        self._t.clear()
        self._p.clear()

    def add(self, samples) -> None:
        """`samples`: [[t_ns, x, y, yaw], ...] in increasing order (they may repeat between STATEs)."""
        samples = list(samples)
        if not samples:
            return
        # Clock going backwards: the Pi restarted.
        if self._t and samples[-1][0] < self._t[-1] - 1_000_000_000:
            self.clear()
            self.resets += 1
        for t, x, y, yaw in samples:
            if self._t and t <= self._t[-1]:
                continue
            if self._t and t - self._t[-1] < 500_000_000 and \
                    np.hypot(x - self._p[-1][0], y - self._p[-1][1]) > self.jump:
                self.clear()         # the EKF restarted: the old poses belong to another frame
                self.resets += 1
            self._t.append(int(t))
            self._p.append((float(x), float(y), float(yaw)))
        i = bisect.bisect_left(self._t, self._t[-1] - self.keep)
        del self._t[:i], self._p[:i]

    def last(self) -> tuple[float, float, float] | None:
        return self._p[-1] if self._p else None

    def t_last(self) -> int | None:
        return self._t[-1] if self._t else None

    def pose_at(self, t_ns: int) -> tuple[float, float, float] | None:
        """Pose interpolated at t_ns. Extrapolates a little forward (the frame may arrive before its
        STATE). None if the history does not cover that instant."""
        n = len(self._t)
        if n == 0:
            return None
        if t_ns < self._t[0]:
            return self._p[0] if self._t[0] - t_ns <= self.extrapolate else None
        if t_ns > self._t[-1]:
            if t_ns - self._t[-1] > self.extrapolate:
                return None
            if n == 1:
                return self._p[0]
            i = n - 2
        else:
            i = max(bisect.bisect_right(self._t, t_ns) - 1, 0)
            if i >= n - 1:
                return self._p[-1]
            if self._t[i + 1] - self._t[i] > 500_000_000:      # gap: do not make it up
                return None
        (x0, y0, a0), (x1, y1, a1) = self._p[i], self._p[i + 1]
        f = (t_ns - self._t[i]) / (self._t[i + 1] - self._t[i])
        return x0 + f * (x1 - x0), y0 + f * (y1 - y0), wrap(a0 + f * wrap(a1 - a0))


class LegFusion:
    """One tag on each leg -> a single point: the centre between the two.

    If one is hidden, the remaining one is corrected with the last separation seen, so that the estimate
    does not jump from one leg to the other (that jump looks like velocity and misleads about where they go).
    """

    def __init__(self, memory_s: float = 3.0):
        self.memory = int(memory_s * 1e9)
        self.reset()

    def reset(self) -> None:
        self._offset: dict[int, tuple[int, np.ndarray]] = {}      # id -> (t, tag - centre) in odom

    def __call__(self, t_ns: int, points: dict[int, np.ndarray]) -> np.ndarray:
        """`points`: {tag id: position in odom}, at least one."""
        if len(points) > 1:
            centre = np.mean(list(points.values()), axis=0)
            for i, p in points.items():
                self._offset[i] = (t_ns, p - centre)
            return centre
        (i, p), = points.items()
        t, offset = self._offset.get(i, (0, None))
        return p if offset is None or t_ns - t > self.memory else p - offset


class PersonKalman:
    """Person in `odom` with constant velocity: state [x, y, vx, vy] (Welch and Bishop 2006).

    In odom, the robot's own rotation does not look like motion of the person. Adapted from the
    v1 PersonTracker, with capture stamps instead of dt steps.
    """

    def __init__(self, accel_std: float = 0.8, noise_m: float = 0.04, gate: float = 13.8,
                 v_max: float = 1.2, horizon_s: float = 1.5, restart_s: float = 3.0):
        self.accel_std = accel_std    # how much the velocity can change [m/s^2]
        self.noise_m = noise_m        # tag position noise at 1 m; grows with distance
        self.gate = gate              # maximum Mahalanobis^2 (13.8 = 99.9 % with 2 degrees of freedom)
        self.v_max = v_max
        self.horizon = horizon_s      # the velocity is not extrapolated beyond this
        self.restart = restart_s
        self.reset()

    def reset(self) -> None:
        self.x: np.ndarray | None = None
        self.P: np.ndarray | None = None
        self.t_ns = 0

    @property
    def initialised(self) -> bool:
        return self.x is not None

    def init(self, t_ns: int, z, distance: float = 1.0) -> None:
        r = self._var(distance)
        self.x = np.array([z[0], z[1], 0.0, 0.0])
        self.P = np.diag([r, r, 0.25, 0.25])
        self.t_ns = t_ns

    def _var(self, distance: float) -> float:
        return (self.noise_m * max(distance, 0.5)) ** 2

    def _propagate(self, dt: float):
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        G = np.array([[dt ** 2 / 2, 0], [0, dt ** 2 / 2], [dt, 0], [0, dt]])
        return F @ self.x, F @ self.P @ F.T + G @ G.T * self.accel_std ** 2

    def update(self, t_ns: int, z, distance: float = 1.0) -> bool:
        """Fuses a position measured in odom. False if the gate rejects it."""
        dt = (t_ns - self.t_ns) / 1e9
        if self.x is None or dt > self.restart or dt < -0.5:
            self.init(t_ns, z, distance)
            return True
        x, P = self._propagate(max(dt, 0.0))
        H = np.eye(2, 4)
        R = np.eye(2) * self._var(distance)
        innov = np.asarray(z) - H @ x
        S = H @ P @ H.T + R
        if innov @ np.linalg.solve(S, innov) > self.gate:
            return False
        K = P @ H.T @ np.linalg.inv(S)
        self.x = x + K @ innov
        v = np.linalg.norm(self.x[2:])
        if v > self.v_max:
            self.x[2:] *= self.v_max / v
        self.P = (np.eye(4) - K @ H) @ P
        self.t_ns = t_ns
        return True

    def position(self, t_ns: int | None = None) -> np.ndarray | None:
        """Position (predicted at t_ns; the velocity stops being extrapolated after `horizon`)."""
        if self.x is None:
            return None
        dt = 0.0 if t_ns is None else min(max((t_ns - self.t_ns) / 1e9, 0.0), self.horizon)
        return self.x[:2] + self.x[2:] * dt

    def velocity(self) -> np.ndarray:
        return np.zeros(2) if self.x is None else self.x[2:].copy()
