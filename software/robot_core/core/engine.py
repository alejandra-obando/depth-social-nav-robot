"""Robot engine: joins link, navigation, FSM and arbiter in one deterministic tick (no I/O).

Order of a tick:
  link watchdog -> Navigation.tick -> FSM (all the events of the tick) -> arbiter -> snapshot.
Time always comes in as an argument (CLOCK_MONOTONIC in ns), so it can be tested without the robot.
"""
from __future__ import annotations

import logging
import math
from collections import deque
from dataclasses import dataclass, replace

from . import arbiter
from .events import FROM_TRACKING, Event, EventType
from .fsm import FSM
from .navigation import Depth, Navigation, NavOutput, Scan, make_navigation
from .state import AUTHORITY, Corners, FinalCmd, GlobalState, Health, Person, Pose, Safety

T_LINK_DOWN_NS = 2_000_000_000      # no CMD -> "No connection" and FSM frozen (§7)
MAX_CMD_AGE_NS = 500_000_000        # a CMD for a frame older than this is useless (network jams)
MAX_EVENT_AGE_NS = 1_000_000_000
MIN_AGE_NS = -50_000_000            # stamp "from the future": different clocks
ODOM_HISTORY_NS = 1_200_000_000     # history sent to the PC (~1 s)

log = logging.getLogger("robot_core")


@dataclass(frozen=True)
class TrackingCmd:
    vx: float
    w: float
    t_capture_ns: int
    person: Person | None = None


@dataclass(frozen=True)
class TickOutput:
    state: GlobalState
    voices: list


class Engine:
    def __init__(self, navigation: Navigation | None = None, fsm: FSM | None = None):
        self.navigation = navigation or make_navigation()
        self.fsm = fsm or FSM()
        self.state = GlobalState()
        self._odom: deque[Pose] = deque()
        self._scan: Scan | None = None
        self._depth: Depth | None = None
        self._order: arbiter.Order | None = None
        self._latency_ms: float | None = None
        self._person: tuple[Person, int] | None = None
        self._corners = Corners()
        self._events: list[Event] = []
        self._down = False
        self._nav: NavOutput | None = None
        self._t_nav: int | None = None
        self._t_tick: int | None = None
        self._nav_error = False
        self.discarded = 0            # CMD / EVENT too old (diagnostics)

    # ------------------------------------------------------------------ inputs
    def receive_odom(self, pose: Pose) -> None:
        if self._odom and pose.t_ns <= self._odom[-1].t_ns:
            return
        self._odom.append(pose)
        while pose.t_ns - self._odom[0].t_ns > ODOM_HISTORY_NS:
            self._odom.popleft()

    def odom_history(self) -> list[Pose]:
        return list(self._odom)

    @property
    def last_scan(self) -> Scan | None:
        return self._scan

    def receive_scan(self, scan: Scan) -> None:
        self._scan = scan

    def receive_depth(self, depth: Depth) -> None:
        self._depth = depth

    def receive_cmd(self, cmd: TrackingCmd, t_rx_ns: int) -> bool:
        """False if it is discarded as too old: it does not move the robot nor count as a live link."""
        age = t_rx_ns - cmd.t_capture_ns
        if not MIN_AGE_NS <= age <= MAX_CMD_AGE_NS:
            self.discarded += 1
            return False
        self._order = arbiter.Order(cmd.vx, cmd.w, t_rx_ns)
        self._latency_ms = age / 1e6
        if cmd.person is not None:
            self._person = (cmd.person, t_rx_ns)
        if self._down:
            self._down = False
            self._events.append(Event(EventType.LINK_OK))
        return True

    def receive_event(self, event: Event, t_capture_ns: int, t_rx_ns: int) -> bool:
        """Event from the PC. Only recent tracking events are accepted."""
        if event.type not in FROM_TRACKING or not MIN_AGE_NS <= t_rx_ns - t_capture_ns <= MAX_EVENT_AGE_NS:
            self.discarded += 1
            return False
        self._events.append(event)
        return True

    # ------------------------------------------------------------------ tick
    def tick(self, t_ns: int) -> TickOutput:
        dt = 0.0 if self._t_tick is None else min(max((t_ns - self._t_tick) / 1e9, 0.0), 0.2)
        self._t_tick = t_ns
        events, self._events = self._events, []
        events = [e for e in events if self.navigation.accepts(e, self.state)]
        t_cmd = self._order.t_ns if self._order else None     # arrival of the last valid CMD
        if not self._down and t_cmd is not None and t_ns - t_cmd >= T_LINK_DOWN_NS:
            self._down = True
            events.append(Event(EventType.LINK_DOWN))

        odom = self._odom[-1] if self._odom else None
        previous = replace(self.state, t_ns=t_ns, person=self._person_at(t_ns), odom=odom)
        try:
            out = self.navigation.tick(self._scan, self._depth, odom, previous)
            self._nav, self._t_nav = out, t_ns
            events.extend(out.events)
            self._nav_error = False
        except Exception:      # a navigation failure stops the robot, not the process
            if not self._nav_error:
                log.exception("Navigation.tick failed: the robot stops")
            self._nav_error = True

        for e in events:
            self._note_corner(e)
        voices = self.fsm.step(dt, events)
        authority = AUTHORITY[self.fsm.state]
        t_odom = odom.t_ns if odom else None
        d = arbiter.arbitrate(t_ns, authority, self._order, self._nav, self._t_nav, t_cmd, t_odom)

        def age(t: int | None) -> float | None:
            return None if t is None else (t_ns - t) / 1e9

        self.state = GlobalState(
            t_ns=t_ns,
            fsm=self.fsm.info(),
            authority=authority,
            person=previous.person,
            corners=replace(self._corners, phase=self.fsm.state.phase),
            safety=Safety(d.mode, d.v_max, d.reason),
            health=Health(age(t_cmd), age(t_odom),
                          age(self._scan.t_ns if self._scan else None),
                          age(self._depth.t_ns if self._depth else None),
                          age(self._t_nav), self._latency_ms, self._down),
            final_cmd=FinalCmd(d.vx, d.w, d.source),
            odom=odom,
        )
        return TickOutput(self.state, voices)

    # ------------------------------------------------------------------
    def _person_at(self, t_ns: int) -> Person | None:
        if self._person is None:
            return None
        p, t_rx = self._person
        extra = max(t_ns - t_rx, 0) / 1e9
        return replace(p, age=p.age + extra, predicted=p.predicted or extra > 0.3)

    def _note_corner(self, e: Event) -> None:
        if e.type not in (EventType.CORNER_SEEN, EventType.CORNER_LIDAR):
            return
        role = e.data.get("role", "far_corner")
        try:
            xy = (float(e.data["x"]), float(e.data["y"]))
        except (KeyError, TypeError, ValueError):
            xy = None
        if xy is not None and not all(map(math.isfinite, xy)):
            xy = None
        if xy is not None:
            self._corners = replace(self._corners, last="start_corner" if role == "start_corner"
                                    else "far_corner")
        if role == "start_corner":
            self._corners = replace(self._corners, start=xy or self._corners.start, start_seen=True)
        else:
            self._corners = replace(self._corners, far=xy or self._corners.far, far_seen=True)
