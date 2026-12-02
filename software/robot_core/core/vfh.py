"""VFH+ in pure Python (adapted from src/navigation/navigation/vfh.py, without numpy: core/ does not import it).

Polar histogram of obstacles in base_link: each point is enlarged by the robot radius plus a margin,
so a free sector means the whole robot fits. A sector is blocked with hysteresis (two thresholds)
and the direction comes from a cost that prefers the goal, the current heading and the previous
choice. The input is (x, y) points in base_link, e.g. the centres of the occupied cells.
"""
from __future__ import annotations

import math


def _diff(a: float, b: float) -> float:
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


class VFH:
    """
    n_sectors     histogram sectors (72 -> 5° each).
    radius        radius [m] of the circle that contains the robot (footprint ±0.153, front 0.163).
    margin        extra clearance per obstacle [m].
    d_max         obstacles farther than this are ignored [m].
    d_block/d_free  a sector is blocked by an enlarged obstacle closer than d_block and freed beyond
                  d_free [m].
    wide          a valley of at least `wide` sectors is "wide": the robot aims `wide // 2` sectors
                  inside its edge, not at its centre.
    mu            cost weights (goal, current heading, previous direction).
    d_stop/d_slow  speed factor 0 if the chosen direction has an obstacle closer than d_stop and 1
                  beyond d_slow [m].
    """

    def __init__(self, n_sectors: int = 72, radius: float = 0.163, margin: float = 0.10,
                 d_max: float = 1.6, d_block: float = 0.55, d_free: float = 0.7, wide: int = 16,
                 mu: tuple[float, float, float] = (5.0, 2.0, 2.0), d_stop: float = 0.28,
                 d_slow: float = 0.8):
        self.n = n_sectors
        self.res = 2 * math.pi / n_sectors
        self.centres = [-math.pi + (i + 0.5) * self.res for i in range(n_sectors)]
        self.r_enl = radius + margin
        self.d_max, self.d_block, self.d_free, self.wide = d_max, d_block, d_free, wide
        self.mu, self.d_stop, self.d_slow = mu, d_stop, d_slow
        self.reset()

    def reset(self) -> None:
        self.blocked = [False] * self.n
        self.previous = 0.0

    def _sector(self, a: float) -> int:
        return int(math.floor((math.atan2(math.sin(a), math.cos(a)) + math.pi) / self.res)) % self.n

    def histogram(self, points) -> list[float]:
        """Per sector: distance from the robot centre to the closest obstacle whose enlarged circle covers it."""
        free = [math.inf] * self.n
        for x, y in points:
            d = math.hypot(x, y)
            if d >= self.d_max:
                continue
            a = math.atan2(y, x)
            h = math.asin(min(1.0, self.r_enl / max(d, 1e-3)))
            lo = int(math.floor((a - h + math.pi) / self.res))
            hi = int(math.floor((a + h + math.pi) / self.res))
            for k in range(lo, hi + 1):
                k %= self.n
                if d < free[k]:
                    free[k] = d
        return free

    def __call__(self, points, goal: float) -> tuple[float | None, float]:
        """`goal`: desired direction in base_link [rad]. Returns (direction [rad], speed factor in
        [0, 1]); the direction is None if every sector is blocked."""
        self.clearance = clr = self.histogram(points)
        self.blocked = [True if d < self.d_block else False if d > self.d_free else b
                        for d, b in zip(clr, self.blocked)]
        free = [not b for b in self.blocked]
        if not any(free):
            return None, 0.0
        direction = goal if all(free) else self._choose(free, goal)
        k = self._sector(direction)
        near = min(clr[(k + o) % self.n] for o in (-1, 0, 1))
        speed = min(max((near - self.d_stop) / (self.d_slow - self.d_stop), 0.0), 1.0)
        self.previous = direction
        return direction, speed

    def _choose(self, free: list[bool], goal: float) -> float:
        n = self.n
        start = free.index(False)               # rotated index 0 is a blocked sector: valleys do not wrap around
        f = free[start:] + free[:start]
        candidates = []
        i = 0
        while i < n:
            if not f[i]:
                i += 1
                continue
            j = i
            while j + 1 < n and f[j + 1]:
                j += 1
            lo, hi, width = (i + start) % n, (j + start) % n, j - i + 1
            if width >= self.wide:
                m = self.wide // 2
                candidates += [self.centres[(lo + m) % n], self.centres[(hi - m) % n]]
                if i + m <= (self._sector(goal) - start) % n <= j - m:
                    candidates.append(goal)         # the goal falls inside the valley
            else:
                candidates.append(self.centres[(lo + width // 2) % n])
            i = j + 1
        mu = self.mu
        return min(candidates, key=lambda c: mu[0] * _diff(c, goal) + mu[1] * _diff(c, 0.0)
                   + mu[2] * _diff(c, self.previous))
