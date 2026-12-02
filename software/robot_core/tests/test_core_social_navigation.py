"""SocialNavigation step 1: LiDAR grid, corridor and dynamic blocking, with synthetic scans."""
import dataclasses
import math

import pytest
from dataclasses import replace

from robot_core.core.events import EventType
from robot_core.core.fsm import FSM
from robot_core.core.navigation import Scan, make_navigation
from robot_core.core.social_navigation import SocialNavigation
from robot_core.core.state import Corners, FsmInfo, GlobalState, Mode, Person, Pose, State

DT = 0.05
N = 450
INC = 2 * math.pi / N
LASER_X = 0.089


def synthetic_scan(t, objects=(), wall=None):
    """Scan in the LD19 frame (x 0.089, yaw -90°). `objects`: circles (x, y, r) in base_link
    with the robot at the origin; `wall`: x of a front wall (optional)."""
    ranges = []
    for i in range(N):
        ang = -math.pi + i * INC - math.pi / 2          # direction in base_link
        dx, dy = math.cos(ang), math.sin(ang)
        best = math.inf
        for ox, oy, r in objects:
            fx, fy = ox - LASER_X, oy
            b = fx * dx + fy * dy
            disc = b * b - (fx * fx + fy * fy - r * r)
            if disc >= 0 and b - math.sqrt(disc) > 0:
                best = min(best, b - math.sqrt(disc))
        if wall is not None and dx > 1e-6:
            best = min(best, (wall - LASER_X) / dx)
        ranges.append(best if best < 8.0 else math.inf)
    return Scan(t, -math.pi, INC, 0.05, 12.0, ranges)


class Bench:
    """Robot standing still at the origin; its own clock and the real FSM to see the transitions."""

    def __init__(self, state=State.FOLLOW, person=None, objects=(), wall=None):
        self.nav = SocialNavigation()
        self.fsm = FSM(state)
        self.t = 10_000_000_000
        self.objects, self.wall, self.person = list(objects), wall, person
        self.events, self.modes = [], []
        self.corners = Corners()

    def step(self, old_scan=False):
        self.t += int(DT * 1e9)
        if self.t % int(0.1e9) < int(DT * 1e9):          # LD19 at 10 Hz
            self.scan = synthetic_scan(self.t - (10**9 if old_scan else 0), self.objects, self.wall)
        odom = Pose(self.t, 0.0, 0.0, 0.0)
        st = GlobalState(t_ns=self.t, fsm=self.fsm.info(), person=self.person, corners=self.corners, odom=odom)
        s = self.nav.tick(getattr(self, "scan", None), None, odom, st)
        self.modes.append(s.mode)
        self.events += [(round((self.t - 10_000_000_000) / 1e9, 2), e) for e in s.events]
        self.fsm.step(DT, s.events)
        return s

    def run(self, seconds, **kw):
        for _ in range(round(seconds / DT)):
            s = self.step(**kw)
        return s

    def types(self):
        return [e.type for _, e in self.events]


def test_make_navigation_returns_the_social_one_that_inherits_the_corner():
    from robot_core.core.manoeuvre import CornerNavigation
    n = make_navigation()
    assert isinstance(n, SocialNavigation) and isinstance(n, CornerNavigation)


def test_without_obstacles_it_does_not_block():
    b = Bench()
    s = b.run(3.0)
    assert b.events == [] and s.mode == Mode.PASS


def test_new_cells_directly_in_the_corridor_are_dynamic():
    b = Bench(wall=0.9)
    b.run(2.0)                                  # static wall at 0.9 m, outside the corridor (0.76)
    assert b.events == []
    b.wall = 0.7                                   # it comes closer: new cells inside the corridor
    b.run(0.3)
    assert b.fsm.state == State.DYNAMIC_BLOCKED


def test_static_seen_from_afar_that_enters_the_corridor_does_not_block():
    # Static because it spent >= 1 s outside the corridor; then the corridor reaches it (robot turns to it).
    b = Bench(wall=1.2)
    b.run(1.5)
    assert all(o[1] == "static" for o in b.nav._occ.values())
    b.nav.g = replace(b.nav.g, length=1.4)          # the corridor reaches it
    b.run(1.0)
    assert b.events == [] and b.fsm.state == State.FOLLOW


def test_object_appearing_in_the_corridor_blocks_and_asks_for_stop():
    b = Bench()
    b.run(1.5)
    b.objects = [(0.5, 0.0, 0.12)]
    s = b.run(0.2)
    assert EventType.DYNAMIC_OBSTACLE in b.types()
    assert b.fsm.state == State.DYNAMIC_BLOCKED
    assert s.mode == Mode.STOP and s.cmd == (0.0, 0.0)


def test_leaves_after_3_s_and_releases_after_0_5_s_clear():
    b = Bench()
    b.run(1.5)
    b.objects = [(0.5, 0.0, 0.12)]
    b.run(0.2)
    b.run(3.0)
    assert b.fsm.state == State.DYNAMIC_BLOCKED
    t0 = b.t
    b.objects = []
    b.run(1.0)
    clear = [(t, e) for t, e in b.events if e.type == EventType.OBSTACLE_CLEAR]
    assert len(clear) == 1 and clear[0][1].data == {"reason": "clear"}
    assert 0.45 <= clear[0][0] - (t0 - 10_000_000_000) / 1e9 <= 0.8
    assert b.fsm.state == State.FOLLOW


def test_stays_9_s_releases_as_static_after_8_s_and_does_not_block_again():
    b = Bench()
    b.run(1.5)
    b.objects = [(0.5, 0.0, 0.12)]
    b.run(0.1)
    t_block = b.t
    b.run(9.0)
    clear = [(t, e) for t, e in b.events if e.type == EventType.OBSTACLE_CLEAR]
    assert len(clear) == 1 and clear[0][1].data == {"reason": "static"}
    assert abs((clear[0][0] * 1e9 + 10_000_000_000 - t_block) / 1e9 - 8.0) < 0.2
    assert b.fsm.state == State.FOLLOW
    assert b.types().count(EventType.DYNAMIC_OBSTACLE) == 1
    assert b.modes[-1] == Mode.PASS


def test_people_taking_turns_do_not_restart_the_timer():
    b = Bench()
    b.run(1.5)
    b.objects = [(0.5, 0.0, 0.12)]
    b.run(0.1)
    t_block = b.t
    for _ in range(3):                              # every 2 s one leaves and another enters, without a gap
        b.run(2.0)
        b.objects = [(0.45, 0.05, 0.12)] if b.objects[0][0] == 0.5 else [(0.5, 0.0, 0.12)]
    b.run(2.5)
    clear = [(t, e) for t, e in b.events if e.type == EventType.OBSTACLE_CLEAR]
    assert clear and clear[0][1].data["reason"] == "static"
    assert abs((clear[0][0] * 1e9 + 10_000_000_000 - t_block) / 1e9 - 8.0) < 0.2


def test_followed_person_inside_the_corridor_does_not_block():
    person = Person(0.6, 0.0, 0.0, 0.0, 0.0, "person_back", False)
    b = Bench(person=person)
    b.run(1.5)
    b.objects = [(0.6, 0.0, 0.2)]
    b.run(3.0)
    assert b.events == [] and b.fsm.state == State.FOLLOW


def test_old_person_estimate_is_not_excluded():
    person = Person(0.6, 0.0, 0.0, 0.0, 2.0, "person_back", True)
    b = Bench(person=person)
    b.run(1.5)
    b.objects = [(0.6, 0.0, 0.2)]
    b.run(0.3)
    assert EventType.DYNAMIC_OBSTACLE in b.types()


def test_corridor_in_follow_points_at_the_person():
    person = Person(2.0, 2.0, 0.0, 0.0, 0.0, "person_back", False)     # 45° to the left
    b = Bench(person=person)
    b.run(1.0)
    b.objects = [(0.5, 0.5, 0.06)]               # inside the turned corridor, outside the straight one
    b.run(0.2)
    assert EventType.DYNAMIC_OBSTACLE in b.types()
    b2 = Bench()
    b2.run(1.0)
    b2.objects = [(0.5, 0.5, 0.06)]
    b2.run(0.5)
    assert b2.events == []


def test_states_without_motion_do_not_block():
    for state in (State.LOST, State.TURN_AROUND, State.SIGNAL, State.WAIT_PERSON):
        b = Bench(state)
        b.run(1.0)
        b.objects = [(0.5, 0.0, 0.12)]
        b.run(1.0)
        assert EventType.DYNAMIC_OBSTACLE not in b.types() and b.fsm.state == state


def test_old_scan_emits_no_events_and_does_not_change_the_output():
    b = Bench()
    b.run(1.0)
    b.objects = [(0.5, 0.0, 0.12)]
    s = b.run(1.0, old_scan=True)
    assert b.events == [] and s.mode == Mode.PASS


def test_old_scan_while_blocked_keeps_stop():
    b = Bench()
    b.run(1.0)
    b.objects = [(0.5, 0.0, 0.12)]
    b.run(0.2)
    b.objects = []
    s = b.run(1.0, old_scan=True)
    assert b.fsm.state == State.DYNAMIC_BLOCKED and s.mode == Mode.STOP


def test_inherited_approach_manoeuvre_keeps_driving():
    n = SocialNavigation()
    odom = Pose(10**10, 0.0, 0.0, 0.0)
    st = GlobalState(t_ns=10**10, fsm=FsmInfo(State.APPROACH, t_in_state=6.0),
                     corners=Corners(far=(2.0, 0.0), last="far_corner"), odom=odom)
    s = n.tick(synthetic_scan(10**10), None, odom, st)
    assert s.cmd is not None and s.cmd[0] > 0 and s.mode == Mode.PASS


# --- VFH avoidance (FOLLOW, APPROACH) -------------------------------------------------------------------------
def _person(x=2.0, y=0.0, age=0.0):
    return Person(x, y, 0.0, 0.0, age, "person_back", False)


def test_follow_with_static_in_the_corridor_overrides_with_vfh_and_returns_to_pass():
    b = Bench(person=_person(), objects=[(0.55, 0.0, 0.15)])
    b.run(9.5)                                            # blocks, after 8 s it becomes static and goes on
    assert b.fsm.state == State.FOLLOW
    s = b.run(0.3)
    assert s.mode == Mode.OVERRIDE and s.cmd[1] != 0.0 and 0.0 <= s.cmd[0] <= 0.12
    b.objects = []                                           # the obstacle disappears
    b.run(0.3)
    assert b.modes[-1] == Mode.OVERRIDE                      # hysteresis: not back to PASS yet
    assert b.run(1.0).mode == Mode.PASS


def test_follow_without_a_fresh_person_does_not_override():
    b = Bench(person=_person(age=2.0), objects=[(0.55, 0.0, 0.15)])
    b.run(12.0)
    assert Mode.OVERRIDE not in b.modes


def test_follow_without_a_gap_for_vfh_stops_and_the_fsm_stays_in_follow():
    ring = [(0.45 * math.cos(a), 0.45 * math.sin(a), 0.12) for a in (i * math.pi / 6 for i in range(12))]
    b = Bench(person=_person(), objects=ring)
    b.run(10.0)
    s = b.run(0.2)
    assert s.mode == Mode.STOP and s.cmd == (0.0, 0.0) and b.fsm.state == State.FOLLOW


# --- GUIDE: manoeuvre route + VFH only with static cells, and DONE ----------------------------------------
def _guide(route_x=3.0, plan=True, **kw):
    """GUIDE with the robot at the origin and the return route (route[0] is the start) straight towards +x.
    plan=False: the return without a map (backwards route + VFH), kept as a fallback when there is no path."""
    b = Bench(State.GUIDE, **kw)
    b.nav.g = dataclasses.replace(b.nav.g, plan_in_guide=plan)
    b.nav.route = [(route_x - 0.2 * k, 0.0) for k in range(round(route_x / 0.2) + 1)]
    return b


def test_guide_with_plan_and_no_static_cells_drives_along_the_route():
    b = _guide()
    s = b.run(1.0)
    assert s.mode == Mode.PASS and s.cmd[0] > 0.0 and abs(s.cmd[1]) < 0.2
    assert b.nav.plan and not b.nav._avoiding


def test_guide_with_plan_goes_around_the_static_object_without_vfh():
    b = _guide(objects=[(0.55, 0.0, 0.15)])
    b.run(9.5)                                            # blocks, after 8 s it becomes static and goes on
    assert b.fsm.state == State.GUIDE
    s = b.run(1.0)
    assert not b.nav._avoiding and s.cmd[1] != 0.0          # turns towards the planned detour, without VFH
    assert min(math.hypot(x - 0.55, y) for x, y in b.nav.plan) > 0.15 + b.nav.map.p.radius - 0.05


def test_guide_with_plan_in_a_thread_waits_still_and_then_drives():
    """On the Pi the plan is computed in another thread: until the first one arrives, the robot waits still."""
    b = _guide()
    b.nav.g = dataclasses.replace(b.nav.g, plan_in_thread=True)
    b.run(0.05)                                           # first tick: the manoeuvre sets the `_target` point
    s = b.run(0.05)
    assert b.nav.plan or s.cmd == (0.0, 0.0)
    b.nav._plan_thread.join(2.0)
    s = b.run(0.5)
    assert b.nav.plan and s.mode == Mode.PASS and s.cmd[0] > 0.0 and not b.nav._avoiding


@pytest.mark.parametrize("threaded", [False, True])
def test_guide_without_a_path_goes_on_with_the_earlier_return(monkeypatch, threaded):
    """Real test on 1 Dec: the plan found no path and the fallback return failed every tick
    (`_i` None): the robot stayed still with the person behind it."""
    import robot_core.core.social_navigation as sn
    monkeypatch.setattr(sn, "plan", lambda *a, **k: None)
    b = _guide()
    b.nav.g = dataclasses.replace(b.nav.g, plan_in_thread=threaded)
    for _ in range(40):                                      # 2 s, several replans
        s = b.run(0.05)
        if b.nav._plan_thread is not None:
            b.nav._plan_thread.join(1.0)
    assert b.nav._no_path                                 # and no tick raised an error
    assert s.cmd[0] > 0.0                                    # it keeps driving along the route


def test_guide_without_static_cells_uses_the_route_cmd():
    b = _guide(plan=False)
    s = b.run(1.0)
    assert s.mode == Mode.PASS and s.cmd[0] > 0.0 and abs(s.cmd[1]) < 1e-6
    assert b.nav._target is not None and not b.nav._avoiding


def test_guide_with_static_on_the_route_uses_vfh_and_returns_to_the_route_cmd():
    b = _guide(plan=False, objects=[(0.55, 0.0, 0.15)])
    b.run(9.5)                                            # blocks, after 8 s it becomes static and goes on
    assert b.fsm.state == State.GUIDE
    s = b.run(0.3)
    assert s.mode == Mode.PASS and s.cmd[1] != 0.0 and b.nav._avoiding   # goes around: not the straight cmd
    b.objects = []
    b.run(0.3)
    assert b.nav._avoiding                                  # 0.5 s hysteresis
    s = b.run(1.0)
    assert not b.nav._avoiding and abs(s.cmd[1]) < 1e-6 and s.cmd[0] > 0.0


def test_guide_fine_tuning_does_not_use_vfh():
    b = _guide(route_x=0.8, objects=[(0.55, 0.0, 0.15)])     # closer than 1 m to the start: fine tuning
    b.run(10.0)
    assert b.nav.fine_tuning and not b.nav._avoiding and b.fsm.state == State.GUIDE


def test_guide_with_a_dynamic_object_blocks_and_returns_without_saying_follow_me():
    b = _guide()
    b.run(1.0)
    b.objects = [(0.5, 0.0, 0.12)]
    b.run(0.5)
    assert b.fsm.state == State.DYNAMIC_BLOCKED and b.fsm.previous == State.GUIDE
    b.objects = []
    assert b.run(1.0).cmd[0] > 0.0 and b.fsm.state == State.GUIDE


def test_done_stops():
    b = Bench(State.DONE)
    s = b.run(0.5)
    assert s.mode == Mode.STOP and s.cmd == (0.0, 0.0)
