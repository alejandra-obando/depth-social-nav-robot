"""Global state of the robot (docs/architecture_v2.md §5): immutable dataclasses.

Every engine tick produces a new snapshot (`GlobalState`), which is logged and sent to the PC.
All timestamps are the Pi's CLOCK_MONOTONIC in nanoseconds (the cam_streamer clock).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum


class State(str, Enum):
    FOLLOW = "FOLLOW"
    LOST = "LOST"
    APPROACH = "APPROACH"
    APPROACH_BLOCKED = "APPROACH_BLOCKED"
    SIGNAL = "SIGNAL"
    TURN_AROUND = "TURN_AROUND"
    GUIDE = "GUIDE"
    WAIT_PERSON = "WAIT_PERSON"
    DONE = "DONE"
    DYNAMIC_BLOCKED = "DYNAMIC_BLOCKED"

    @property
    def phase(self) -> int:
        """Exam phase. DYNAMIC_BLOCKED counts as phase 1 (the state it returns to decides)."""
        return 2 if self in (State.TURN_AROUND, State.GUIDE, State.WAIT_PERSON, State.DONE) else 1


class Authority(str, Enum):
    TRACKING = "TRACKING"
    NAVIGATION = "NAVIGATION"
    FSM = "FSM"  # the robot stands still (SIGNAL) or nobody drives (DONE)


class Mode(str, Enum):
    """Safety mode requested by navigation (layer 1 of the arbiter, §7)."""
    PASS = "PASS"
    LIMIT = "LIMIT"
    STOP = "STOP"
    OVERRIDE = "OVERRIDE"


# Motion authority per state (§6).
AUTHORITY = {
    State.FOLLOW: Authority.TRACKING,
    State.LOST: Authority.TRACKING,
    State.SIGNAL: Authority.FSM,
    State.APPROACH: Authority.NAVIGATION,
    State.APPROACH_BLOCKED: Authority.NAVIGATION,
    State.TURN_AROUND: Authority.NAVIGATION,
    State.GUIDE: Authority.NAVIGATION,
    State.WAIT_PERSON: Authority.NAVIGATION,
    State.DYNAMIC_BLOCKED: Authority.NAVIGATION,
    State.DONE: Authority.FSM,
}


@dataclass(frozen=True)
class Pose:
    """Robot pose in the `odom` frame."""
    t_ns: int
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class Person:
    """Estimate of the followed person computed by the PC, in the `odom` frame."""
    x: float
    y: float
    vx: float
    vy: float
    age: float           # [s] since the tag was last seen
    role: str            # role of the tag that was seen (person_back, person_chest)
    predicted: bool      # True if the last frame did not see it (extrapolated position)


@dataclass(frozen=True)
class Corners:
    start: tuple[float, float] | None = None    # (x, y) in odom
    far: tuple[float, float] | None = None
    start_seen: bool = False
    far_seen: bool = False
    last: str | None = None                     # role of the last corner reported
    phase: int = 1


@dataclass(frozen=True)
class FsmInfo:
    state: State = State.FOLLOW
    previous: State | None = None
    t_in_state: float = 0.0     # [s]; does not advance while the link is down
    frozen: bool = False


@dataclass(frozen=True)
class Safety:
    mode: Mode = Mode.PASS
    v_max: float | None = None
    reason: str = ""


@dataclass(frozen=True)
class Health:
    """Age [s] of the last message from each source (None = never arrived)."""
    cmd_age: float | None = None
    odom_age: float | None = None
    scan_age: float | None = None
    depth_age: float | None = None
    nav_age: float | None = None
    latency_ms: float | None = None   # frame capture -> arrival of its CMD
    link_down: bool = False


@dataclass(frozen=True)
class FinalCmd:
    vx: float = 0.0
    w: float = 0.0
    source: str = "startup"


@dataclass(frozen=True)
class GlobalState:
    t_ns: int = 0
    fsm: FsmInfo = field(default_factory=FsmInfo)
    authority: Authority = Authority.TRACKING
    person: Person | None = None
    corners: Corners = field(default_factory=Corners)
    safety: Safety = field(default_factory=Safety)
    health: Health = field(default_factory=Health)
    final_cmd: FinalCmd = field(default_factory=FinalCmd)
    odom: Pose | None = None
