"""FOLLOW, LOST and recovery logic with synthetic data (no images or sockets).

The bench uses the real robot_core FSM fed with the Follower's events.
"""
import numpy as np
import pytest

from estimation import CameraMount, to_robot
from robot_core.core.arbiter import V_MAX, W_MAX
from robot_core.core.events import Event, EventType
from robot_core.core.fsm import FSM, T_SEARCH
from robot_core.core.state import State
from tracking import HERE, Config, Follower, load_config

S = 1_000_000_000
MS = 1_000_000
DT = 0.04                                   # 25 fps
CAM = CameraMount(x=0.163, y=0.0, yaw=0.0, pitch=0.0)


class Bench:
    """Closes the loop: person in odom -> camera measurement -> Follower -> unicycle robot + FSM."""

    def __init__(self, move=True, delay=0, tau_motor=0.0, noise=0.0):
        self.queue = [(0.0, 0.0)] * delay       # frames between deciding a cmd and applying it
        self.tau, self.vel = tau_motor, np.zeros(2)
        self.noise, self.rng = noise, np.random.default_rng(3)
        self.f = Follower(Config(camera=CAM))
        self.fsm = FSM()
        self.pose = np.zeros(3)
        self.t = 10 * S
        self.person = None                  # (x, y) in odom or None (not visible)
        self.move = move
        self.voices, self.events, self.outputs = [], [], []
        self._odom = [[self.t, 0.0, 0.0, 0.0]]
        self.state_age = 0.0

    def state(self):
        return {"fsm": {"state": self.fsm.state.value, "t_in_state": self.fsm.t_in_state,
                        "frozen": self.fsm.frozen}, "odom": self._odom}

    def measurement(self):
        if self.person is None:
            return None
        b = to_robot(self.pose, self.person) - (CAM.x, CAM.y)
        if b[0] < 0.2 or abs(np.arctan2(b[1], b[0])) > np.radians(28) or np.hypot(*b) > 2.3:
            return None
        b = b + self.rng.normal(0, self.noise, 2)
        return {0: (float(-b[1]), float(b[0]))}

    def frame(self, has_image=True):
        self.t += int(DT * S)
        self._odom.append([self.t, *map(float, self.pose)])
        self._odom = self._odom[-25:]
        r = self.f.process(self.t, self.measurement(), self.state(), self.state_age, has_image)
        self.voices += self.fsm.step(DT, [Event(EventType(e)) for e in r.events])
        self.events += r.events
        self.outputs.append(r)
        if self.move:
            self.queue.append((r.vx, r.w))
            self.vel += (np.array(self.queue.pop(0)) - self.vel) * min(DT / max(self.tau, DT), 1.0)
            self.pose[2] += self.vel[1] * DT
            self.pose[:2] += self.vel[0] * DT * np.array([np.cos(self.pose[2]), np.sin(self.pose[2])])
        return r

    def run(self, seconds, person=...):
        """`person`: (x, y), None or a function of t (s since the start of this stretch)."""
        for i in range(round(seconds / DT)):
            if person is not ...:
                self.person = person(i * DT) if callable(person) else person
            r = self.frame()
        return r

    def distance(self):
        return float(np.hypot(*(np.array(self.person) - self.pose[:2])))


def test_the_yaml_config_loads_and_matches_the_robot():
    p = load_config(HERE / "tracking.yaml").params           # the yaml is where it is tuned
    assert p.t_advance == T_SEARCH                            # the "I lost you" voice and the turn, together
    assert 0 < p.v_max <= V_MAX and 0 < p.w_max <= W_MAX


def test_without_a_person_it_never_moves_or_emits_anything():
    b = Bench()
    b.run(20.0, None)
    assert all(r.vx == 0 and r.w == 0 and r.person is None for r in b.outputs)
    assert b.events == [] and b.fsm.state == State.FOLLOW and b.voices == []


def test_isolated_detections_do_not_acquire():
    b = Bench()
    for _ in range(10):
        b.run(2 * DT, (1.2, 0.0))
        b.run(DT, None)
    assert b.events == [] and all(r.vx == 0 for r in b.outputs)


def test_acquires_with_3_frames():
    b = Bench()
    b.run(2 * DT, (1.2, 0.0))
    assert b.events == []
    r = b.frame()
    assert r.events == ["PERSON_SEEN"] and b.voices == ["ready_follow"]
    assert r.person["x"] == pytest.approx(1.2, abs=0.01) and not r.person["predicted"]


def test_follow_converges_to_0_9_without_oscillating():
    b = Bench()
    b.run(25.0, (1.15, 0.25))
    assert b.distance() == pytest.approx(0.9, abs=0.07)
    assert abs(np.arctan2(*(np.array(b.person) - b.pose[:2])[::-1]) - b.pose[2]) < 0.08
    v = np.array([r.vx for r in b.outputs])
    w = np.array([r.w for r in b.outputs])
    assert v.max() <= 0.19 and np.abs(w).max() <= 1.0
    assert np.abs(np.diff(v)).max() <= 0.8 * DT + 1e-9 and np.abs(np.diff(w)).max() <= 3.0 * DT + 1e-9
    assert (np.diff(np.sign(w[np.abs(w) > 0.02])) != 0).sum() <= 1          # no snaking
    assert b.fsm.state == State.FOLLOW and np.all(v[-50:] < 0.05)


def test_follow_without_oscillating_with_delay_motor_ramp_and_noise():
    # 0.2 s of link + 0.3 s of motor time constant + 1 cm of noise on the tag.
    b = Bench(delay=5, tau_motor=0.3, noise=0.01)
    b.run(30.0, (1.2, 0.45))
    headings = np.arctan2(*(np.array(b.person) - b.pose[:2])[::-1]) - b.pose[2]
    assert b.distance() == pytest.approx(0.9, abs=0.1) and abs(headings) < 0.1
    w = np.array([r.w for r in b.outputs])
    assert (np.diff(np.sign(w[np.abs(w) > 0.08])) != 0).sum() <= 1
    assert np.abs(w[-250:]).max() < 0.1 and max(r.vx for r in b.outputs[-250:]) < 0.06
    b.run(20.0, lambda t: (1.2 + 0.15 * t, 0.45))             # and walking
    assert 0.85 < b.distance() < 1.25 and b.fsm.state == State.FOLLOW
    assert np.std([r.vx for r in b.outputs[-200:]]) < 0.02


def test_follow_person_walking_at_robot_speed():
    b = Bench()
    b.run(30.0, lambda t: (1.0 + 0.15 * t, 0.0))
    assert 0.85 < b.distance() < 1.2
    assert "PERSON_FAR" not in b.events and "too_far" not in b.voices
    assert np.std([r.vx for r in b.outputs[-250:]]) < 0.015


def test_too_close_neither_advances_nor_reverses():
    b = Bench()
    r = b.run(3.0, (0.7, 0.0))
    assert r.vx == 0.0 and b.pose[0] == pytest.approx(0.0, abs=1e-3)


def test_fast_person_emits_far_and_then_near():
    b = Bench()
    b.run(2.0, (1.0, 0.0))
    b.run(2.5, lambda t: (1.0 + 0.45 * t, 0.0))
    assert "PERSON_FAR" in b.events and b.voices.count("too_far") == 1
    assert b.fsm.state == State.FOLLOW
    still = tuple(b.person)
    b.run(8.0, still)
    assert "PERSON_NEAR" in b.events and not b.f.far


def test_more_than_1_2_m_but_approaching_does_not_warn():
    b = Bench()
    b.run(8.0, (1.45, 0.0))                 # far at first, but the distance goes down
    assert "PERSON_FAR" not in b.events


def test_standing_beyond_1_5_m_warns():
    b = Bench(move=False)
    b.run(2.0, (1.8, 0.0))
    assert "PERSON_FAR" in b.events


def test_one_missing_frame_is_not_a_loss():
    b = Bench()
    b.run(3.0, (1.3, 0.0))
    b.run(0.32, None)
    assert b.fsm.state == State.FOLLOW and b.outputs[-1].vx > 0
    assert "PERSON_LOST" not in b.events


def test_short_occlusion_advances_at_half_speed_and_recovers():
    b = Bench()
    b.run(3.0, (1.4, 0.0))
    b.run(1.3, None)
    assert b.fsm.state == State.LOST
    r = b.outputs[-1]
    assert r.mode == "advance" and r.vx == pytest.approx(0.095, abs=0.01)
    b.person = (1.4, 0.0)
    r = b.frame()                               # a single tag close to the prediction recovers
    assert "PERSON_SEEN" in r.events and b.fsm.state == State.FOLLOW
    assert b.voices == ["ready_follow", "found"]


def test_long_occlusion_speaks_searches_both_sides_and_recovers():
    b = Bench()
    b.run(3.0, (1.3, 0.2))
    b.run(2.1, None)                            # includes the braking ramp
    pos = b.pose[:2].copy()
    b.run(0.1)
    side, centre = b.f.search.side, b.f.search.centre
    turns = []                                  # turn relative to the centre, positive towards the first side
    for _ in range(int(32 / DT)):
        r = b.frame()
        assert r.mode == "search" and r.vx == 0
        turns.append(side * np.arctan2(np.sin(b.pose[2] - centre), np.cos(b.pose[2] - centre)))
    assert b.fsm.state == State.LOST and b.pose[:2] == pytest.approx(pos)
    assert b.voices.count("lost") >= 4
    first = int(np.argmax(np.array(turns) > 1.55))
    assert min(turns[:first]) > -0.2            # first towards one side, up to ~100°
    assert max(turns) > 2.35 and min(turns) < -2.35     # in the end it covers ±150°
    b.person = tuple(b.pose[:2] + 1.2 * np.array([np.cos(b.pose[2]), np.sin(b.pose[2])]))
    b.run(0.2)
    assert b.fsm.state == State.FOLLOW and b.voices[-1] == "found"


@pytest.mark.parametrize("side", [1, -1])
def test_searches_first_where_they_went(side):
    b = Bench()
    b.run(3.0, (1.2, 0.0))
    b.run(0.8, lambda t: (b.pose[0] + 1.1, side * 0.6 * t))       # crosses to one side
    hidden = (float(b.pose[0] + 0.2), side * 1.4)                 # and ends up to the side
    b.run(0.8, None)
    assert b.f.search.side == side and b.f.search.sure
    w = []
    for _ in range(int(10 / DT)):
        b.person = hidden
        w.append(b.frame().w)
        if b.fsm.state == State.FOLLOW:
            break
    assert b.fsm.state == State.FOLLOW and len(w) * DT < 6.0
    assert all(x * side >= -1e-9 for x in w[:-1])                 # it never turned the other way


@pytest.mark.parametrize("side", [1, -1])
def test_was_at_one_side_of_the_image_and_still(side):
    b = Bench(move=False)
    b.run(2.0, (1.2, side * 0.45))
    b.run(0.6, None)
    assert b.f.search.side == side and b.f.search.sure


def legs(b, centre, visible=(0, 4), separation=0.22):
    """Measurements of the two tags (id 0 on the left, id 4 on the right) of a person at `centre`."""
    measures = {}
    for i, dy in ((0, separation / 2), (4, -separation / 2)):
        b.person = (centre[0], centre[1] + dy)
        m = Bench.measurement(b)
        if i in visible and m is not None:
            measures[i] = m[0]
    return measures or None


def with_legs(b, seconds, centre, visible=(0, 4)):
    for k in range(round(seconds / DT)):
        c = centre(k * DT) if callable(centre) else centre
        m = legs(b, c, visible)
        b.measurement = lambda: m
        r = b.frame()
    return r


def test_two_legs_give_the_centre_and_hiding_one_does_not_move_the_estimate():
    b = Bench(move=False)
    with_legs(b, 2.0, (1.2, 0.0))
    assert b.f.kalman.position() == pytest.approx([1.2, 0.0], abs=0.01)
    for visible in ((4,), (0,), (0, 4), (4,)):
        with_legs(b, 0.5, (1.2, 0.0), visible)
        assert b.f.kalman.position() == pytest.approx([1.2, 0.0], abs=0.02)
        assert np.linalg.norm(b.f.kalman.velocity()) < 0.05


def test_one_leg_hides_and_they_leave_on_the_other_side():
    # What was seen in recording e1_1130_190609: the left tag is covered and the person leaves to the left.
    b = Bench()
    with_legs(b, 3.0, (1.2, 0.0))
    x = float(b.pose[0] + 1.1)
    with_legs(b, 0.4, (x, 0.0), (4,))
    with_legs(b, 0.6, lambda t: (x, 0.5 * t), (4,))
    b.measurement = lambda: None
    b.run(0.6, None)
    assert b.f.search.side == 1 and b.f.search.sure
    assert b.outputs[-1].w > 0


def test_reappears_far_from_the_prediction_needs_3_frames():
    b = Bench(move=False)
    b.run(2.0, (1.2, 0.5))
    b.run(1.0, None)
    b.person = (1.4, -0.6)                      # 1.1 m from the prediction
    b.frame()
    b.frame()
    assert b.fsm.state == State.LOST
    b.frame()
    assert b.fsm.state == State.FOLLOW
    assert b.f.kalman.position() == pytest.approx([1.4, -0.6], abs=0.02)


def test_video_gap_does_not_declare_a_loss():
    b = Bench()
    b.run(2.0, (1.2, 0.0))
    b.person = None
    b.t += 5 * S                                # 5 s without frames (WiFi cut)
    b._odom = [[b.t, *map(float, b.pose)]]
    r = b.frame()
    assert "PERSON_LOST" not in r.events and b.f.presence == Follower.SEEN
    b.run(0.6, None)
    assert b.fsm.state == State.LOST


def test_repeats_the_event_if_the_fsm_does_not_match():
    b = Bench()
    b.run(2.0, (1.2, 0.0))
    b.person = None
    b.fsm.step(DT, [Event(EventType.LINK_DOWN)])    # frozen: ignores the loss
    b.run(1.0)
    assert b.fsm.state == State.FOLLOW
    b.fsm.step(DT, [Event(EventType.LINK_OK)])
    b.run(0.4)
    assert b.fsm.state == State.LOST


@pytest.mark.parametrize("case", ["no_state", "stale_state", "frozen", "other_state"])
def test_without_a_reliable_state_the_cmd_is_zero(case):
    b = Bench()
    b.run(2.0, (1.5, 0.3))
    assert b.outputs[-1].vx > 0
    if case == "no_state":
        r = b.f.process(b.t + 40 * MS, b.measurement(), None)
    else:
        if case == "stale_state":
            b.state_age = 0.8
        elif case == "frozen":
            b.fsm.frozen = True
        else:
            b.fsm.state = State.SIGNAL
        r = b.frame()
    assert (r.vx, r.w) == (0.0, 0.0)


def test_frames_from_the_other_camera_do_not_count_as_absence():
    b = Bench()
    b.run(2.0, (1.2, 0.0))
    b.person = None
    for _ in range(50):
        b.frame(has_image=False)
    assert b.f.presence == Follower.SEEN


def test_without_recent_odometry_it_does_not_move():
    b = Bench()
    b.run(2.0, (1.5, 0.0))
    old = b.state()
    r = b.f.process(b.t + S, b.measurement(), old, 0.0)
    assert (r.vx, r.w) == (0.0, 0.0)


def test_odometry_reset_forgets_the_person():
    b = Bench()
    b.run(2.0, (1.2, 0.0))
    b.pose[:] = (2.0, 2.0, 1.0)
    r = b.frame()
    assert b.f.presence == Follower.NEVER and (r.vx, r.w) == (0.0, 0.0)
