"""Full engine (social navigation + FSM + arbiter) with a unicycle robot and a simulated LiDAR."""
import math

import pytest

from robot_core.core.state import State, Person, Pose
from robot_core.core.events import Event, EventType
from robot_core.core.fsm import FSM
from robot_core.core.navigation import Scan
from robot_core.core.engine import TrackingCmd, Engine

DT = 0.05
MS = 1_000_000
N = 450
INC = 2 * math.pi / N
LASER_X = 0.089
OBJ_RADIUS = 0.15


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def world_scan(t, x, y, yaw, objects):
    """LD19 (x 0.089, yaw -90°) at the pose (x, y, yaw) with columns (cx, cy) of radius OBJ_RADIUS."""
    sx, sy = x + LASER_X * math.cos(yaw), y + LASER_X * math.sin(yaw)
    ranges = []
    for i in range(N):
        a = yaw - math.pi - math.pi / 2 + i * INC
        dx, dy = math.cos(a), math.sin(a)
        best = math.inf
        for cx, cy in objects:
            fx, fy = cx - sx, cy - sy
            b = fx * dx + fy * dy
            disc = b * b - (fx * fx + fy * fy - OBJ_RADIUS ** 2)
            if disc >= 0 and b - math.sqrt(disc) > 0:
                best = min(best, b - math.sqrt(disc))
        ranges.append(best if best < 8.0 else math.inf)
    return Scan(t, -math.pi, INC, 0.05, 12.0, ranges)


class World:
    """The PC sends cmd (0, 0) (or a simple follower) and whatever person it is given."""

    def __init__(self, state=State.FOLLOW, pose=(0.0, 0.0, 0.0), objects=(), corner=(2.6, 0.0),
                 start=None, person=None):
        self.n = Engine(fsm=FSM(state))
        self.t = 1_000_000_000
        self.x, self.y, self.yaw = pose
        self.objects, self.corner = list(objects), corner     # corner None: the PC does not report it
        self.person = person              # (x, y) | None
        self.follow = False                 # the PC follows the person (FOLLOW)
        self.follows_behind = False            # the person walks behind the robot (GUIDE)
        self.behind = False
        self.person_age = 0.05            # [s] since the PC saw the tag (more: someone hides it)
        self.voices, self.hist = [], []
        self.events = []
        if start is not None:
            self.n.receive_event(Event(EventType.CORNER_SEEN, {"role": "start_corner", "x": start[0],
                                                              "y": start[1]}), self.t, self.t)

    def step(self):
        self.t += 50 * MS
        self.n.receive_odom(Pose(self.t, self.x, self.y, _wrap(self.yaw)))
        if self.t % (100 * MS) == 0:
            self.n.receive_scan(world_scan(self.t, self.x, self.y, self.yaw, self.objects))
        state = self.n.state.fsm.state
        if self.follows_behind and state == State.GUIDE and self.person is not None:
            px, py = self.x - 0.7 * math.cos(self.yaw), self.y - 0.7 * math.sin(self.yaw)
            dx, dy = px - self.person[0], py - self.person[1]
            d = math.hypot(dx, dy)
            k = min(0.3 * DT, d) / d if d else 0.0
            self.person = (self.person[0] + dx * k, self.person[1] + dy * k)
        vx, w, person, ev = self._pc(state)
        self.n.receive_cmd(TrackingCmd(vx, w, self.t - 60 * MS, person), self.t)
        if state in (State.FOLLOW, State.APPROACH) and self.corner is not None:
            ev.append(Event(EventType.CORNER_SEEN, {"role": "far_corner", "x": self.corner[0],
                                                  "y": self.corner[1]}))
        if self.behind and state == State.WAIT_PERSON:
            ev.append(Event(EventType.PERSON_BEHIND))
        for e in ev:
            self.n.receive_event(e, self.t - 60 * MS, self.t)
        s = self.n.tick(self.t)
        self.voices += s.voices
        c = s.state.final_cmd
        self.yaw += c.w * DT
        self.x += c.vx * DT * math.cos(self.yaw)
        self.y += c.vx * DT * math.sin(self.yaw)
        self.hist.append((s.state.fsm.state, c.vx, c.w, c.source, s.state.safety.mode,
                          self.x, self.y, min([math.hypot(self.x - ox, self.y - oy) for ox, oy in self.objects],
                                              default=9.9)))
        return s.state

    def _pc(self, state):
        """What the PC sends in this step: (vx, w, person, events). Here a simple follower; the
        tests in pc/tests replace it with the real PC Follower."""
        vx, w, person = 0.0, 0.0, None
        if self.person is not None:
            person = Person(self.person[0], self.person[1], 0.0, 0.0, self.person_age, "person_back",
                              self.person_age > 0.1)
            if self.follow and state == State.FOLLOW and self.person_age < 1.0:
                dx, dy = self.person[0] - self.x, self.person[1] - self.y
                vx = max(0.0, min(0.19, 0.6 * (math.hypot(dx, dy) - 0.9)))
                w = max(-1.0, min(1.0, 1.4 * _wrap(math.atan2(dy, dx) - self.yaw)))
        return vx, w, person, []

    def until(self, state, limit=60.0):
        for _ in range(round(limit / DT)):
            e = self.step()
            if e.fsm.state == state:
                return e
        raise AssertionError(f"did not reach {state}: {e.fsm.state}, pose={self.x:.2f},{self.y:.2f}, cmd={e.final_cmd}")

    def run(self, seconds):
        for _ in range(round(seconds / DT)):
            e = self.step()
        return e

    def states(self):
        out = []
        for h in self.hist:
            if not out or out[-1] != h[0]:
                out.append(h[0])
        return out

    def distance_to(self, p):
        return math.hypot(p[0] - self.x, p[1] - self.y)


# The footprint is ±0.153 m: closer than this to the column centre means hitting it.
COLLISION = OBJ_RADIUS + 0.153


def test_full_run_with_a_column_on_the_way_out_the_return_follows_the_detour():
    m = World(objects=[(1.2, 0.05)], corner=(2.6, 0.0), person=(-0.7, 0.0))
    m.follows_behind = m.behind = True
    m.until(State.DONE, 250.0)
    assert [e for e in m.states() if e != State.DYNAMIC_BLOCKED] == [
        State.APPROACH, State.SIGNAL, State.TURN_AROUND, State.WAIT_PERSON, State.GUIDE, State.DONE]
    assert min(h[7] for h in m.hist) > COLLISION
    assert math.hypot(m.x, m.y) < 0.3 and m.voices[-1] == "arrived"
    assert m.voices.count("follow_me") == 1
    way_out = [h for h in m.hist if h[0] == State.APPROACH]
    way_back = [h for h in m.hist if h[0] == State.GUIDE]
    assert max(abs(h[6]) for h in way_out) > 0.2                   # went around the column
    assert max(abs(h[6]) for h in way_back) > 0.2               # and the return repeats the detour
    assert not any(h[3] == "OVERRIDE" for h in way_back)         # no VFH: the route already avoids it
    still_pose = (m.x, m.y, m.yaw)
    m.run(3.0)
    assert (m.x, m.y, m.yaw) == still_pose and m.n.state.fsm.state == State.DONE
    assert max(h[1] for h in way_back) <= 0.15 + 1e-9 and max(abs(h[2]) for h in m.hist) <= 0.5 + 1e-9


def _return_with_route(**kw):
    """GUIDE from (2.5, 0) facing the start (0, 0), with the straight phase-1 route already recorded."""
    m = World(State.GUIDE, pose=(2.5, 0.0, math.pi), person=(3.2, 0.0), **kw)
    m.follows_behind = True
    m.n.navigation.route = [(0.2 * k, 0.0) for k in range(14)]
    return m


def test_guide_with_a_new_static_object_on_the_return_route_goes_around_and_back_to_the_route():
    m = _return_with_route()
    m.run(5.0)                                                  # already on the route
    assert m.x < 2.2
    m.objects = [(0.8, 0.0)]                                       # appears further ahead, outside the corridor
    m.until(State.DONE, 120.0)
    assert min(h[7] for h in m.hist) > COLLISION
    assert max(abs(h[6]) for h in m.hist) > 0.2                    # it left the route
    assert math.hypot(m.x, m.y) < 0.3 and m.voices[-1] == "arrived"   # it came back to the route and reached the start
    assert "follow_me" not in m.voices and max(h[1] for h in m.hist) <= 0.15 + 1e-9


def test_guide_with_a_dynamic_object_on_the_route_waits_and_goes_on_without_saying_follow_me():
    m = _return_with_route()
    m.run(3.0)
    x = m.x
    m.objects = [(m.x - 0.55, 0.0)]                                # appears inside the corridor
    m.run(1.5)
    assert m.n.state.fsm.state == State.DYNAMIC_BLOCKED
    stopped_x = m.x
    m.run(1.0)
    assert m.x == stopped_x and stopped_x < x
    m.objects = []                                                 # it leaves
    m.run(2.0)
    assert m.n.state.fsm.state == State.GUIDE and m.x < stopped_x - 0.05
    assert "follow_me" not in m.voices and m.voices.count("excuse_me") == 1


def test_guide_ignores_tracking_events():
    m = _return_with_route()
    for e in (EventType.PERSON_LOST, EventType.PERSON_FAR, EventType.PERSON_BEHIND, EventType.CORNER_SEEN):
        m.n.receive_event(Event(e), m.t, m.t)
    m.run(1.0)
    assert m.n.state.fsm.state == State.GUIDE and m.voices == []


def test_follow_with_a_static_obstacle_uses_override_and_returns_to_pass():
    m = World(objects=[(1.0, 0.0)], person=(3.0, 0.0), corner=None)
    m.run(1.5)                                                  # the grid already sees the column as static
    m.follow = True
    m.run(30.0)
    assert m.n.state.fsm.state == State.FOLLOW
    assert any(h[3] == "OVERRIDE" for h in m.hist)
    assert min(h[7] for h in m.hist) > COLLISION
    assert m.hist[-1][3] == "TRACKING" and m.x > 1.5
    assert max(h[1] for h in m.hist if h[3] == "OVERRIDE") <= 0.12 + 1e-9


def test_follow_without_a_fresh_person_does_not_override():
    m = World(objects=[(0.7, 0.0)], person=(3.0, 0.0), corner=None)
    m.run(1.5)
    m.person = None
    m.run(2.0)
    assert not any(h[3] == "OVERRIDE" for h in m.hist[-30:])


def test_approach_with_an_obstacle_goes_around_it_and_does_not_repeat_the_wait_after_a_block():
    m = World(objects=[(1.0, 0.0)], corner=(2.6, 0.0))
    m.until(State.SIGNAL, 80.0)
    assert min(h[7] for h in m.hist) > COLLISION
    # the initial 5 s wait happens only once
    standing = [h for h in m.hist if h[0] == State.APPROACH and h[1] == 0 and h[2] == 0]
    assert len(standing) < round(7.0 / DT)


WALL = [(2.70, k * 0.25) for k in range(-4, 5)]                  # 5 cm in front of the tag
L_SHAPE = [(2.75, k * 0.25) for k in range(-3, 4)] + [(2.75 - k * 0.25, 0.55) for k in range(4)]


@pytest.mark.parametrize("stand", [WALL, L_SHAPE, [(2.60, 0.0)]], ids=["wall", "L_shape", "post"])
def test_approach_does_not_avoid_the_stand_of_the_corner_tag(stand):
    """Run 1130_204603: 0.6 m from the tag the avoidance took its stand for an obstacle and oscillated."""
    m = World(corner=(2.6, 0.0), objects=stand, person=(-0.7, 0.0))
    m.until(State.SIGNAL, 60.0)
    assert m.distance_to((2.6, 0.0)) == pytest.approx(0.5, abs=0.05) and abs(m.y) < 0.05
