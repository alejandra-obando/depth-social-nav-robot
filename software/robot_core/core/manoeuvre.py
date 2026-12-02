"""Corner manoeuvre and return to the start (docs/architecture_v2.md §9). Pure Python.

  APPROACH     waits for the person to step aside and drives (go-to-goal in polar coordinates, Aicardi
               et al. 1995) to `distance` from the corner tag -> CORNER_REACHED.
  TURN_AROUND  turns 180° and moves `advance` forward, measured with odometry -> TURN_COMPLETE.
  GUIDE        drives the phase-1 route backwards to where it started -> START_REACHED. Closer than
               `fine_radius` to the start it looks for the arrival tag: if it sees it, it stops at
               `distance` from it (as in APPROACH); if not, it stops where it started, with odometry only.
  Others       PASS; in SIGNAL and WAIT_PERSON the robot stands still.

Each phase has its own tag (pc/tags.yaml): far_corner on the way out and start_corner (arrival) on
the way back.

The route is the odometry recorded from the moment the person was first seen (the robot had not
moved yet) until the corner, with the loops removed.

It does not avoid obstacles: only the LiDAR brake protects it (if something crosses, the robot waits).
Going back the way it came avoids the fixed obstacles, including the low ones the LiDAR cannot see.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .events import Event, EventType
from .navigation import Navigation, NavOutput
from .state import GlobalState, Pose, State


@dataclass(frozen=True)
class ManoeuvreParams:
    t_step_aside: float = 5.0     # [s] standing still while "Step aside" plays and the person moves away
    distance: float = 0.5         # [m] from base_link (centre of the wheel axle) to the tag
    tolerance: float = 0.02       # [m]
    heading_tolerance: float = 0.15  # [rad] on arrival it ends up facing the tag
    v_max: float = 0.12           # [m/s]
    v_min: float = 0.04
    w_max: float = 0.5            # [rad/s]
    w_min: float = 0.2            # below this the robot may not move
    kp_v: float = 0.5             # [1/s]
    kp_w: float = 1.4
    advance: float = 0.5          # [m] after turning
    turn_tolerance: float = 0.035   # [rad]
    # Return (GUIDE)
    route_step: float = 0.2       # [m] between recorded points
    loop_closure: float = 0.25    # [m] passing this close to an earlier point erases the detour
    lookahead: float = 0.35       # [m] chases the first route point farther than this
    v_guide: float = 0.15         # [m/s]
    start_tolerance: float = 0.15   # [m]
    fine_radius: float = 1.0      # [m] from the start: from here on it looks for the arrival tag


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(v: float, m: float) -> float:
    return max(-m, min(m, v))


class CornerNavigation(Navigation):
    def __init__(self, params: ManoeuvreParams = ManoeuvreParams()):
        self.p = params
        self._state: State | None = None
        self.route: list[tuple[float, float]] = []   # [0] is where it started
        self._i: int | None = None                   # route point being chased
        self._target: tuple[float, float] | None = None  # that point, in odom (None if no route is chased)
        self._arrival: tuple[float, float] | None = None  # arrival tag seen on the way back
        self._reset()

    def _reset(self) -> None:
        self._role: str | None = None       # corner fixed when entering APPROACH
        self._arrived = False
        self._waited = False                # the `t_step_aside` wait is over
        self._turned = 0.0                  # [rad] turned in TURN_AROUND
        self._yaw: float | None = None
        self._start: tuple[float, float, float] | None = None   # pose at the end of the turn

    def accepts(self, event: Event, state: GlobalState) -> bool:
        """The arrival tag (start_corner) does not count in phase 1."""
        return not (event.type == EventType.CORNER_SEEN and event.data.get("role") == "start_corner"
                    and state.fsm.state in (State.FOLLOW, State.LOST, State.APPROACH))

    def tick(self, scan, depth, odom: Pose | None, state: GlobalState) -> NavOutput:
        name = state.fsm.state
        # DYNAMIC_BLOCKED is transparent: coming back does not restart the manoeuvre (nor repeat the wait).
        effective = state.fsm.previous if name == State.DYNAMIC_BLOCKED and state.fsm.previous else name
        if effective != self._state:
            self._state = effective
            self._reset()
        phase1 = name in (State.FOLLOW, State.LOST, State.APPROACH)
        if phase1 and odom is not None and state.person is not None:
            self._record(odom)
        if effective != State.GUIDE:
            self.fine_tuning = False
        still = NavOutput(cmd=(0.0, 0.0))
        if odom is None or state.fsm.frozen:
            return still
        if name == State.APPROACH:
            return self._approach(odom, state)
        if name == State.TURN_AROUND:
            return self._turn_around(odom)
        if name == State.GUIDE:
            return self._guide(odom, state)
        return still

    def _record(self, odom: Pose) -> None:
        q = (odom.x, odom.y)
        self._i = None
        if self.route and math.dist(q, self.route[-1]) < self.p.route_step:
            return
        for k in range(len(self.route) - 3):         # the last 3 are always close
            if math.dist(q, self.route[k]) < self.p.loop_closure:
                del self.route[k + 1:]
                return
        self.route.append(q)

    def _guide(self, odom: Pose, state: GlobalState) -> NavOutput:
        p = self.p
        arrived = NavOutput(cmd=(0.0, 0.0), events=[Event(EventType.START_REACHED)])
        self._target = None
        if self._arrived:
            return arrived
        if not self.route:
            return NavOutput(cmd=(0.0, 0.0))
        here = (odom.x, odom.y)
        self.fine_tuning = self._arrival is not None or math.dist(here, self.route[0]) <= p.fine_radius
        if self.fine_tuning and state.corners.start is not None:
            self._arrival = state.corners.start
        if self._arrival is not None:
            cmd = self._towards_tag(odom, self._arrival)
            if cmd is None:
                self._arrived = True
                return arrived
            return NavOutput(cmd=cmd)
        if self._i is None:
            self._i = min(range(len(self.route)), key=lambda k: math.dist(here, self.route[k]))
        while self._i > 0 and math.dist(here, self.route[self._i]) < p.lookahead:
            self._i -= 1
        x, y = self.route[self._i]
        self._target = (x, y)
        d = math.hypot(x - odom.x, y - odom.y)
        if self._i == 0 and d <= p.start_tolerance:
            self._arrived = True
            return arrived
        heading = _wrap(math.atan2(y - odom.y, x - odom.x) - odom.yaw)
        w = _clamp(p.kp_w * heading, p.w_max)
        if abs(heading) >= 0.6:                      # turn first, then drive
            return NavOutput(cmd=(0.0, math.copysign(max(abs(w), p.w_min), w)))
        v = p.v_guide if self._i else min(p.kp_v * d, p.v_guide)
        return NavOutput(cmd=(max(v * math.cos(heading) ** 2, p.v_min), w))

    def _goal(self, state: GlobalState) -> tuple[float, float] | None:
        """Tag of the corner APPROACH is heading to (fixed on entry)."""
        self._role = self._role or state.corners.last
        return state.corners.start if self._role == "start_corner" else state.corners.far

    def _approach(self, odom: Pose, state: GlobalState) -> NavOutput:
        p = self.p
        arrived = NavOutput(cmd=(0.0, 0.0), events=[Event(EventType.CORNER_REACHED)])
        if self._arrived:
            return arrived
        goal = self._goal(state)
        if goal is None:
            return NavOutput(cmd=(0.0, 0.0))
        cmd = self._towards_tag(odom, goal)
        if cmd is None:
            self._arrived = True
            return arrived
        self._waited = self._waited or state.fsm.t_in_state >= p.t_step_aside
        if not self._waited:
            return NavOutput(cmd=(0.0, 0.0))
        return NavOutput(cmd=cmd)

    def _towards_tag(self, odom: Pose, goal) -> tuple[float, float] | None:
        """(v, w) to end up at `distance` from `goal` facing it; None if it is already there."""
        p = self.p
        dx, dy = goal[0] - odom.x, goal[1] - odom.y
        remaining = math.hypot(dx, dy) - p.distance
        heading = _wrap(math.atan2(dy, dx) - odom.yaw)
        close = remaining <= p.tolerance
        if close and abs(heading) <= p.heading_tolerance:
            return None
        w = _clamp(p.kp_w * heading, p.w_max)
        if close:                            # already at the distance: it only has to face it
            return 0.0, math.copysign(max(abs(w), p.w_min), w)
        v = 0.0
        if abs(heading) < 0.6:               # turn first, then drive
            v = max(min(p.kp_v * remaining, p.v_max) * math.cos(heading) ** 2, p.v_min)
        return v, w

    def _turn_around(self, odom: Pose) -> NavOutput:
        p = self.p
        if self._yaw is not None:
            self._turned += _wrap(odom.yaw - self._yaw)
        self._yaw = odom.yaw
        if self._start is None:
            missing = math.pi - self._turned  # always to the left
            if abs(missing) > p.turn_tolerance:
                w = math.copysign(min(max(abs(p.kp_w * missing), p.w_min), p.w_max), missing)
                return NavOutput(cmd=(0.0, w))
            self._start = (odom.x, odom.y, odom.yaw)
        x, y, heading = self._start
        missing = p.advance - ((odom.x - x) * math.cos(heading) + (odom.y - y) * math.sin(heading))
        if missing <= p.tolerance:
            return NavOutput(cmd=(0.0, 0.0), events=[Event(EventType.TURN_COMPLETE)])
        v = max(min(p.kp_v * missing, p.v_max), p.v_min)
        return NavOutput(cmd=(v, _clamp(p.kp_w * _wrap(heading - odom.yaw), p.w_max)))
