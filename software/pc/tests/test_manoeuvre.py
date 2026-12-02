"""Corner manoeuvre seen from the PC: the Follower's reports and the full chain with drawn
images (real detection -> protocol -> robot engine -> unicycle robot)."""
import math

import cv2
import numpy as np
import pytest

from detection import load_roles
from estimation import CameraMount
from follow import Pipeline
from protocol import CAM_C270, CAM_D415, HEADER_LEN, pack_cmd, pack_event, unpack_state
from robot_core import protocol as pr
from robot_core.core.engine import Engine
from robot_core.core.state import Pose, State
from streamer_simulator import HELLO
from synthetic_scene import draw
from tracking import BehindWatch, Config, CornerParams, CornerWatch, load_config
from video_receiver import Frame

S = 1_000_000_000
MS = 1_000_000
CAM = CameraMount(x=0.163, y=0.0, yaw=0.0, pitch=0.0)


def tags(*points, pose=(0.0, 0.0, 0.0)):
    """[(id, role, (x, y) in base_link)] -> camera measurements."""
    return [(i, role, *CAM.to_camera(p)) for i, role, p in points]


def reports(watch, seconds, measures, t0=0):
    out = []
    for k in range(round(seconds * 25)):
        d = watch(t0 + k * 40 * MS, (0.0, 0.0, 0.0), measures)
        if d:
            out.append(d)
    return out


def test_a_close_corner_is_reported_in_odom_every_200_ms():
    v = CornerWatch(CornerParams(), CAM)
    a = reports(v, 2.0, tags((6, "far_corner", (1.5, 0.3))))
    assert len(a) == 10 and v.target == 6
    assert a[-1] == {"role": "far_corner", "x": 1.5, "y": 0.3}


def test_a_far_corner_or_unconfigured_role_is_not_reported():
    assert reports(CornerWatch(CornerParams(), CAM), 2.0, tags((6, "far_corner", (2.1, 0.0)))) == []
    only_far = CornerWatch(CornerParams(), CAM)
    assert reports(only_far, 2.0, tags((3, "start_corner", (1.0, 0.0)))) == []


def test_an_isolated_corner_detection_is_not_enough():
    v = CornerWatch(CornerParams(), CAM)
    for k in range(20):
        measures = tags((6, "far_corner", (1.2, 0.0))) if k % 20 < 2 else []
        assert v(k * 40 * MS, (0.0, 0.0, 0.0), measures) is None


def test_of_two_corners_it_locks_on_the_closest_and_does_not_switch():
    v = CornerWatch(CornerParams(roles=("start_corner", "far_corner")), CAM)
    a = reports(v, 1.0, tags((6, "far_corner", (1.6, -0.4)), (3, "start_corner", (1.1, 0.5))))
    assert v.target == 3 and {x["role"] for x in a} == {"start_corner"}
    assert reports(v, 1.0, tags((6, "far_corner", (0.6, 0.0))), t0=2 * S) == []


def test_lets_go_of_the_corner_it_stops_seeing_and_reports_the_other():
    v = CornerWatch(CornerParams(roles=("start_corner", "far_corner")), CAM)
    reports(v, 1.0, tags((3, "start_corner", (1.0, 0.5))))
    a = reports(v, 1.0, tags((6, "far_corner", (1.2, 0.0))), t0=5 * S)
    assert v.target == 6 and a and {x["role"] for x in a} == {"far_corner"}


def test_person_behind_needs_one_second_in_a_row():
    v = BehindWatch(CornerParams())
    assert not any(v(k * 40 * MS, [1.0]) for k in range(24))
    assert v(25 * 40 * MS, [1.0])
    v.reset()
    assert not any(v(k * 400 * MS, [1.0]) for k in range(20))      # in jumps it does not count
    v.reset()
    assert not any(v(k * 40 * MS, [2.5]) for k in range(60))       # too far
    assert not any(v(k * 40 * MS, []) for k in range(60))


def test_the_config_tells_far_corner_6_from_arrival_3():
    c = load_config()
    assert c.corner.roles == ("far_corner",) and c.corner.arrival_roles == ("start_corner",)
    r = load_roles()
    assert r["far_corner"].ids == (6,) and r["start_corner"].ids == (3,) and c.corner.require_behind


class World:
    """Real PC pipeline and real robot engine, joined by the protocol bytes."""

    def __init__(self):
        self.pipe = Pipeline(Config(camera=CameraMount()), threads=2)
        self.n = Engine()
        self.t = 10 * S
        self.pose = np.zeros(3)
        self.person = None
        self.behind = False
        self.voices, self.states = [], []
        self.corner = (2.6, 0.2)
        self.arrival = None                     # tag 3 at the start corner
        self.size = load_roles()["far_corner"].size
        self._seq = 0
        self._state = None

    def step(self, dt=0.04):
        self.t += int(dt * S)
        self.n.receive_odom(Pose(self.t, *map(float, self.pose)))
        back = self.n.state.fsm.state in (State.WAIT_PERSON, State.GUIDE)
        if self.n.state.fsm.state == State.GUIDE and self._seq % 3 == 0:
            back = False                        # on the way back frames from both cameras arrive
        cam = CAM_C270 if back else CAM_D415
        if cam == CAM_D415:
            others = [(6, self.size, self.corner)]
            if self.arrival:
                others.append((3, load_roles()["start_corner"].size, self.arrival))
            img = draw(self.person, self.pose, others=others)
        else:                                   # rear camera: the chest, 1 m behind
            img = draw(None, others=[(1, 0.0755, (1.0, 0.0))] if self.behind else [])
        jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 50])[1].tobytes()
        c = Frame(cam, self._seq, self.t, self.t, jpg, cv2.imdecode(np.frombuffer(jpg, np.uint8), 0))
        s = self.pipe.process(c, HELLO, self._state, 0.0)
        for e in s.events:
            m = pack_event(e, self.t, s.data.get(e))
            assert self.n.receive_event(*pr.unpack_event(m[HEADER_LEN:]), self.t + 20 * MS)
        m = pack_cmd(s.vx, s.w, self.t, s.person)
        self.n.receive_cmd(pr.unpack_cmd(m[HEADER_LEN:]), self.t + 20 * MS)
        r = self.n.tick(self.t + 30 * MS)
        self._seq += 1
        self._state = unpack_state(pr.pack_state(r.state, self.n.odom_history(), self._seq)[HEADER_LEN:])
        self.voices += r.voices
        v, w = r.state.final_cmd.vx, r.state.final_cmd.w
        self.pose[2] += w * dt
        self.pose[:2] += v * dt * np.array([math.cos(self.pose[2]), math.sin(self.pose[2])])
        if not self.states or self.states[-1] != r.state.fsm.state:
            self.states.append(r.state.fsm.state)
        return r.state

    def until(self, state, limit):
        for _ in range(round(limit / 0.04)):
            if self.step().fsm.state == state:
                return
        raise AssertionError(f"did not reach {state}: {self.states} pose={self.pose}")


@pytest.mark.parametrize("start_tag", [None, (-0.8, 0.1)])
def test_the_full_exam_out_to_the_corner_and_back_to_the_start(start_tag):
    m = World()
    m.arrival = start_tag
    for _ in range(25):                         # the corner in sight, but no person: still
        m.step()
    assert m.states == [State.FOLLOW] and np.all(m.pose == 0)
    # The person walks ahead towards the corner.
    for k in range(round(6.0 / 0.04)):
        m.person = (min(1.0 + 0.15 * k * 0.04, 2.0), 0.45)
        if m.step().fsm.state != State.FOLLOW:
            break
    assert m.states[-1] == State.APPROACH and m.pose[0] > 0.5
    m.person = None                             # steps aside
    m.until(State.SIGNAL, 30.0)
    distance = math.dist(m.pose[:2], m.corner)
    assert distance == pytest.approx(0.5, abs=0.06)
    arrival = m.pose.copy()
    m.until(State.WAIT_PERSON, 30.0)
    assert m.pose[2] - arrival[2] == pytest.approx(math.pi, abs=0.1)
    assert math.dist(m.pose[:2], arrival[:2]) == pytest.approx(0.5, abs=0.05)
    for _ in range(50):
        assert m.step().fsm.state == State.WAIT_PERSON
    m.behind = True
    m.until(State.GUIDE, 4.0)
    assert m.states == [State.FOLLOW, State.APPROACH, State.SIGNAL, State.TURN_AROUND,
                        State.WAIT_PERSON, State.GUIDE]
    assert [v for v in m.voices if v != "too_far"] == ["ready_follow", "step_aside", "corner", "get_behind",
                                                       "follow_me"]
    # Phase 2: moves a little, the person stays behind and the robot waits for them.
    for _ in range(round(3.0 / 0.04)):
        m.step()
    m.behind = False
    m.until(State.WAIT_PERSON, 4.0)
    stopped = m.pose.copy()
    assert math.dist(stopped[:2], (0.0, 0.0)) > 0.4
    for _ in range(50):
        m.step()
    assert np.allclose(m.pose, stopped)
    m.behind = True
    m.until(State.GUIDE, 4.0)
    m.until(State.DONE, 60.0)
    if start_tag is None:                       # no tag: where it started, by odometry
        assert math.dist(m.pose[:2], (0.0, 0.0)) <= 0.2
    else:                                       # with a tag: 0.5 m from it and facing it
        assert math.dist(m.pose[:2], start_tag) == pytest.approx(0.5, abs=0.06)
        heading = math.atan2(start_tag[1] - m.pose[1], start_tag[0] - m.pose[0]) - m.pose[2]
        assert abs(math.atan2(math.sin(heading), math.cos(heading))) < 0.2
    for _ in range(25):
        assert m.step().final_cmd.vx == 0.0
    assert m.voices[-1] == "arrived"
