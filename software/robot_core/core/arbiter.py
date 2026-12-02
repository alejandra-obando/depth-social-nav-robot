"""Two-layer arbiter (docs/architecture_v2.md §7). Pure function: no state of its own.

  1. Safety (always): the navigation mode (PASS / LIMIT / STOP / OVERRIDE).
  2. Mission: the FSM state decides which source has the authority.
Each source expires after 300 ms. Above everything: without a recent CMD from the PC (link) or
without recent odometry, the robot stops. The output is saturated to the robot limits.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .navigation import NavOutput
from .state import Authority, Mode

TIMEOUT_NS = 300_000_000      # command sources
TIMEOUT_ODOM_NS = 500_000_000
CLOCK_MARGIN_NS = 100_000_000
V_MAX = 0.19                  # [m/s]
W_MAX = 1.0                   # [rad/s]


@dataclass(frozen=True)
class Order:
    vx: float
    w: float
    t_ns: int                 # arrival at the robot


@dataclass(frozen=True)
class Decision:
    vx: float
    w: float
    source: str
    mode: Mode
    v_max: float | None
    reason: str


def _fresh(t_now: int, t_ns: int | None, limit: int = TIMEOUT_NS) -> bool:
    # The network thread may stamp a message just after the tick read the clock: negative margin.
    return t_ns is not None and -CLOCK_MARGIN_NS <= t_now - t_ns <= limit


def _clamp(v: float, m: float) -> float:
    return float(max(-m, min(m, v))) if math.isfinite(v) else 0.0


def arbitrate(t_ns: int, authority: Authority, tracking: Order | None,
              navigation: NavOutput | None, t_navigation_ns: int | None,
              t_cmd_ns: int | None, t_odom_ns: int | None) -> Decision:
    """`t_cmd_ns`: arrival of the last valid CMD (link alive)."""
    nav_alive = navigation is not None and _fresh(t_ns, t_navigation_ns)
    mode = navigation.mode if nav_alive else Mode.STOP
    v_max = navigation.v_max if nav_alive else None
    v_max = float(v_max) if v_max is not None and math.isfinite(v_max) else None

    def stop(source: str, reason: str) -> Decision:
        return Decision(0.0, 0.0, source, mode, v_max, reason)

    if not _fresh(t_ns, t_cmd_ns):
        return stop("link", "no CMD from the PC in 300 ms")
    if not _fresh(t_ns, t_odom_ns, TIMEOUT_ODOM_NS):
        return stop("no_odom", "no recent odometry")
    if not nav_alive:
        return stop("navigation_silent", "navigation is not talking")

    # Layer 2: the source with the authority.
    cmd, source, reason = (0.0, 0.0), authority.value, ""
    if authority == Authority.TRACKING:
        if tracking is not None and _fresh(t_ns, tracking.t_ns):
            cmd = (tracking.vx, tracking.w)
        else:
            reason = "tracking is not talking"
    elif authority == Authority.NAVIGATION:
        if navigation.cmd is not None:
            cmd = navigation.cmd
        else:
            reason = "navigation without a command"

    # Layer 1: safety.
    if mode == Mode.STOP:
        cmd, source, reason = (0.0, 0.0), "STOP", "navigation asks for STOP"
    elif mode == Mode.OVERRIDE:
        if navigation.cmd is None:
            cmd, source, reason = (0.0, 0.0), "STOP", "OVERRIDE without cmd"
        else:
            cmd, source, reason = navigation.cmd, "OVERRIDE", ""
    elif mode == Mode.LIMIT:
        if v_max is None:
            cmd, reason = (0.0, cmd[1]), "LIMIT without v_max"
        else:
            cmd, reason = (min(cmd[0], max(v_max, 0.0)), cmd[1]), reason or "LIMIT"

    return Decision(_clamp(cmd[0], V_MAX), _clamp(cmd[1], W_MAX), source, mode, v_max, reason)
