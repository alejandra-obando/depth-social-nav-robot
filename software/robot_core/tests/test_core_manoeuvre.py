"""Corner manoeuvre with the full engine and a unicycle robot (no I/O)."""
import math

import pytest

from robot_core.core.state import State, GlobalState, FsmInfo, Pose
from robot_core.core.events import Event, EventType
from robot_core.core.manoeuvre import CornerNavigation
from robot_core.core.engine import TrackingCmd, Engine

DT = 0.05
MS = 1_000_000


class Bench:
    """The PC sends cmd (0, 0) and reports the corner while the FSM follows or approaches."""

    def __init__(self, corner=(1.5, 0.0), role="far_corner", yaw=0.0):
        self.n = Engine()
        self.t = 1_000_000_000
        self.x, self.y, self.yaw = 0.0, 0.0, yaw
        self.corner, self.role = corner, role
        self.voices, self.history = [], []
        self.pc_alive = True
        self.behind = False

    def step(self):
        self.t += 50 * MS
        self.n.receive_odom(Pose(self.t, self.x, self.y, math.atan2(math.sin(self.yaw), math.cos(self.yaw))))
        state = self.n.state.fsm.state
        if self.pc_alive:
            self.n.receive_cmd(TrackingCmd(0.0, 0.0, self.t - 60 * MS), self.t)
            events = []
            if state in (State.FOLLOW, State.APPROACH):
                events.append(Event(EventType.CORNER_SEEN, {"role": self.role, "x": self.corner[0],
                                                           "y": self.corner[1]}))
            if self.behind:
                events.append(Event(EventType.PERSON_BEHIND))
            for e in events:
                self.n.receive_event(e, self.t - 60 * MS, self.t)
        s = self.n.tick(self.t)
        self.voices += s.voices
        v, w = s.state.final_cmd.vx, s.state.final_cmd.w
        self.yaw += w * DT
        self.x += v * DT * math.cos(self.yaw)
        self.y += v * DT * math.sin(self.yaw)
        self.history.append((s.state.fsm.state, v, w, self.x, self.y, self.yaw))
        return s.state

    def until(self, state, limit=60.0):
        for _ in range(round(limit / DT)):
            e = self.step()
            if e.fsm.state == state:
                return e
        raise AssertionError(f"did not reach {state}: it is in {e.fsm.state}, cmd={e.final_cmd}")

    def distance(self):
        return math.hypot(self.corner[0] - self.x, self.corner[1] - self.y)

    def heading_to_corner(self):
        a = math.atan2(self.corner[1] - self.y, self.corner[0] - self.x) - self.yaw
        return math.atan2(math.sin(a), math.cos(a))


@pytest.mark.parametrize("corner,role,yaw", [((1.7, 0.0), "far_corner", 0.0),
                                             ((1.2, 0.8), "far_corner", 0.0),
                                             ((-0.9, -1.1), "far_corner", 3.0)])
def test_goes_to_the_corner_signals_turns_advances_and_waits(corner, role, yaw):
    b = Bench(corner, role, yaw)
    b.until(State.APPROACH, 1.0)
    for _ in range(round(4.8 / DT)):                       # leaves time to step aside
        b.step()
    assert (b.x, b.y, b.yaw) == (0.0, 0.0, yaw)
    b.until(State.SIGNAL)
    assert b.distance() == pytest.approx(0.5, abs=0.04) and abs(b.heading_to_corner()) < 0.16
    arrival = (b.x, b.y, b.yaw)
    b.until(State.TURN_AROUND, 4.0)
    assert (b.x, b.y, b.yaw) == arrival                    # in SIGNAL it does not move
    b.until(State.WAIT_PERSON)
    assert b.yaw - arrival[2] == pytest.approx(math.pi, abs=0.1)
    assert math.hypot(b.x - arrival[0], b.y - arrival[1]) == pytest.approx(0.5, abs=0.04)
    assert b.distance() == pytest.approx(1.0, abs=0.08)   # it moved away from the corner
    still_pose = (b.x, b.y, b.yaw)
    for _ in range(round(8.0 / DT)):
        b.step()
    b.behind = True
    b.until(State.GUIDE, 1.0)
    for _ in range(round(3.0 / DT)):
        b.step()
    assert (b.x, b.y, b.yaw) == still_pose                     # no route recorded (there was never a person): still
    assert b.voices == ["step_aside", "corner", "get_behind", "get_behind", "follow_me"]
    v = [h[1] for h in b.history]
    w = [abs(h[2]) for h in b.history]
    assert max(v) <= 0.12 and min(v) >= 0 and max(w) <= 0.5


def test_if_already_closer_it_only_faces_it_and_does_not_back_up():
    b = Bench((0.4, 0.2))
    b.until(State.SIGNAL)
    assert all(h[1] == 0 for h in b.history) and abs(b.heading_to_corner()) < 0.16


def test_link_cut_stops_the_manoeuvre_and_resumes_it():
    b = Bench((1.7, 0.0))
    b.until(State.APPROACH, 1.0)
    for _ in range(round(8.0 / DT)):
        b.step()
    assert b.x > 0.1
    b.pc_alive = False
    for _ in range(round(0.4 / DT)):
        b.step()
    x = b.x
    for _ in range(round(4.0 / DT)):
        b.step()
    assert b.x == x and b.n.state.fsm.frozen
    b.pc_alive = True
    b.until(State.WAIT_PERSON)
    assert "no_link" in b.voices


def test_after_a_block_approach_does_not_repeat_the_5_s_wait():
    from robot_core.core.state import GlobalState, Corners, FsmInfo
    from robot_core.core.manoeuvre import CornerNavigation
    nav = CornerNavigation()
    pose = Pose(0, 0.0, 0.0, 0.0)
    corners = Corners(far=(3.0, 0.0), last="far_corner")

    def tick(state, previous, t_in):
        return nav.tick(None, None, pose, GlobalState(fsm=FsmInfo(state, previous, t_in), corners=corners))

    assert tick(State.APPROACH, State.FOLLOW, 3.0).cmd == (0.0, 0.0)          # waiting
    assert tick(State.APPROACH, State.FOLLOW, 5.1).cmd[0] > 0                 # now it drives
    assert tick(State.DYNAMIC_BLOCKED, State.APPROACH, 1.0).cmd == (0.0, 0.0)
    assert tick(State.APPROACH, State.DYNAMIC_BLOCKED, 0.05).cmd[0] > 0    # comes back without waiting
    # a block during the wait does repeat it
    nav2 = CornerNavigation()
    nav2.tick(None, None, pose, GlobalState(fsm=FsmInfo(State.APPROACH, State.FOLLOW, 2.0), corners=corners))
    nav2.tick(None, None, pose, GlobalState(fsm=FsmInfo(State.DYNAMIC_BLOCKED, State.APPROACH, 0.1),
                                             corners=corners))
    s = nav2.tick(None, None, pose, GlobalState(fsm=FsmInfo(State.APPROACH, State.DYNAMIC_BLOCKED, 0.05),
                                                 corners=corners))
    assert s.cmd == (0.0, 0.0)


def test_the_route_erases_the_detours():
    nav = CornerNavigation()
    out = [(0.1 * k, 0.0) for k in range(21)]
    detour = [(2.0, 0.1 * k) for k in range(1, 9)] + [(2.0 - 0.1 * k, 0.8) for k in range(1, 9)]
    closing = [(1.2, 0.8 - 0.1 * k) for k in range(1, 9)]       # back to (1.2, 0)
    rest = [(1.2, -0.1 * k) for k in range(1, 9)]
    for x, y in out + detour + closing + rest:
        nav._record(Pose(0, x, y, 0.0))
    assert nav.route[0] == (0.0, 0.0) and nav.route[-1] == pytest.approx((1.2, -0.8), abs=0.2)
    assert max(x for x, _ in nav.route) < 1.5 and max(y for _, y in nav.route) <= 0.0


def test_the_arrival_tag_does_not_end_phase_1():
    nav = CornerNavigation()
    arrival = Event(EventType.CORNER_SEEN, {"role": "start_corner", "x": 5.0, "y": 0.0})
    far = Event(EventType.CORNER_SEEN, {"role": "far_corner", "x": 0.8, "y": 1.0})
    for state in (State.FOLLOW, State.LOST, State.APPROACH):
        g = GlobalState(fsm=FsmInfo(state))
        assert not nav.accepts(arrival, g) and nav.accepts(far, g)
    assert nav.accepts(arrival, GlobalState(fsm=FsmInfo(State.GUIDE)))
