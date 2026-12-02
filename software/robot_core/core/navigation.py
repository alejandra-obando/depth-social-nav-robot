"""Navigation interface (docs/architecture_v2.md §9). Pure Python.

To plug in another navigation, change what `make_navigation()` returns to your class (it can live in
another file of core/). That is all: the engine already calls `tick` at 20 Hz, applies the mode in the
arbiter and hands the events to the FSM.
Today it returns `SocialNavigation` (core/social_navigation.py: LiDAR grid, dynamic blocking and VFH
avoidance), which inherits `CornerNavigation` (core/manoeuvre.py: reach the corner, turn around and
drive the phase-1 route backwards in GUIDE).

  - `scan`: latest LD19 `Scan` (base_laser frame: x 0.089 m, yaw -90°) or None.
  - `depth`: latest D415 `Depth` (raw Z16) or None.
  - `odom`: latest `Pose` (odometry/filtered) or None.
  - `state`: `GlobalState`; the followed person is in `state.person` (odom frame).

Check the age of `scan.t_ns` and `depth.t_ns` against `state.t_ns`: the last sample is passed even
if it is old. If `tick` raises an exception or takes too long, the arbiter stops the robot after
300 ms.
"""
from __future__ import annotations

from dataclasses import dataclass, field

from .events import Event
from .state import GlobalState, Mode, Pose


@dataclass(frozen=True)
class Scan:
    t_ns: int
    angle_min: float
    increment: float
    range_min: float
    range_max: float
    ranges: tuple | list


@dataclass(frozen=True)
class Depth:
    t_ns: int
    width: int
    height: int
    scale: float         # metres per unit
    data: bytes          # width*height uint16 little-endian, row by row


@dataclass(frozen=True)
class NavOutput:
    mode: Mode = Mode.PASS
    v_max: float | None = None                    # for LIMIT
    cmd: tuple[float, float] | None = None        # for OVERRIDE or when navigation has the authority
    events: list[Event] = field(default_factory=list)


class Navigation:
    fine_tuning = False   # in GUIDE: asks for the front camera at a higher fps to look for the arrival tag

    def accepts(self, event: Event, state: GlobalState) -> bool:
        """False to ignore a tracking event (the engine neither records it nor passes it to the FSM)."""
        return True

    def tick(self, scan: Scan | None, depth: Depth | None,
             odom: Pose | None, state: GlobalState) -> NavOutput:
        raise NotImplementedError


def make_navigation() -> Navigation:
    from .social_navigation import SocialNavigation     # imported here: it imports this module
    return SocialNavigation()
