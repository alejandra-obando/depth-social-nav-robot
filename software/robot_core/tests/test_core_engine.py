"""Full engine without I/O: link down, discarded messages, navigation and robot without a PC."""
import subprocess
import sys
from pathlib import Path

import pytest

from robot_core import protocol as pr
from robot_core.core.state import State, Mode, Person, Pose
from robot_core.core.events import Event, EventType
from robot_core.core.navigation import Navigation, NavOutput
from robot_core.core.engine import TrackingCmd, Engine

MS = 1_000_000


class Bench:
    """Engine at 20 Hz with odometry; `pc` = (vx, w) sent by the PC every tick (or None)."""

    def __init__(self, engine=None):
        self.n = engine or Engine()
        self.t = 1_000_000_000
        self.voices = []
        self.out = None

    def run(self, seconds, pc=None, events=()):
        for _ in range(round(seconds * 20)):
            self.t += 50 * MS
            self.n.receive_odom(Pose(self.t, 0.0, 0.0, 0.0))
            if pc is not None:
                self.n.receive_cmd(TrackingCmd(*pc, self.t - 60 * MS), self.t)
            for e in events:
                self.n.receive_event(Event(e), self.t - 60 * MS, self.t)
            s = self.n.tick(self.t)
            self.voices += s.voices
            self.out = s.state
        return self.out


def test_without_pc_the_cmd_is_zero_and_there_is_no_voice():
    b = Bench()
    e = b.run(10.0)
    assert (e.final_cmd.vx, e.final_cmd.w) == (0, 0) and b.voices == [] and not e.fsm.frozen


def test_live_pc_moves():
    e = Bench().run(0.5, pc=(0.1, 0.3))
    assert (e.final_cmd.vx, e.final_cmd.w, e.final_cmd.source) == (0.1, 0.3, "TRACKING")
    assert e.health.latency_ms == pytest.approx(60)


def test_short_cut_stops_after_300_ms_without_voice():
    b = Bench()
    b.run(0.5, pc=(0.1, 0.0))
    assert b.run(0.25).final_cmd.vx == 0.1
    assert b.run(0.1).final_cmd.vx == 0.0
    b.run(0.65)                                  # 1 s in total
    assert b.voices == [] and not b.out.fsm.frozen
    assert b.run(0.1, pc=(0.1, 0.0)).final_cmd.vx == 0.1


def test_long_cut_freezes_and_resumes():
    b = Bench()
    b.run(0.5, pc=(0.1, 0.0))
    b.run(0.1, pc=(0.1, 0.0), events=[EventType.PERSON_LOST])
    b.run(0.5, pc=(0.0, 0.0))
    t_before = b.out.fsm.t_in_state
    e = b.run(1.9)
    assert not e.fsm.frozen
    b.voices.clear()
    e = b.run(3.1)                               # 5 s cut
    assert e.fsm.frozen and e.health.link_down and e.fsm.state == State.LOST
    assert b.voices == ["no_link"]
    assert t_before + 1.9 < e.fsm.t_in_state < t_before + 2.1     # frozen after 2 s
    e = b.run(0.1, pc=(0.0, 0.2))
    assert not e.fsm.frozen and e.fsm.state == State.LOST and e.final_cmd.w == 0.2


def test_old_or_future_cmd_is_discarded():
    b = Bench()
    b.run(0.1)
    assert not b.n.receive_cmd(TrackingCmd(0.1, 0, b.t - 600 * MS), b.t)
    assert not b.n.receive_cmd(TrackingCmd(0.1, 0, b.t + 60 * MS), b.t)
    assert b.run(0.05).final_cmd.vx == 0 and b.n.discarded == 2


def test_jammed_cmds_do_not_revive_the_link():
    b = Bench()
    b.run(0.5, pc=(0.1, 0.0))
    b.run(3.0)
    b.n.receive_cmd(TrackingCmd(0.1, 0, b.t - 2500 * MS), b.t)
    e = b.run(0.05)
    assert e.fsm.frozen and e.final_cmd.vx == 0


def test_old_or_foreign_events_are_discarded():
    b = Bench()
    b.run(0.1, pc=(0, 0))
    assert not b.n.receive_event(Event(EventType.PERSON_LOST), b.t - 2000 * MS, b.t)
    assert not b.n.receive_event(Event(EventType.LINK_OK), b.t, b.t)
    assert not b.n.receive_event(Event(EventType.DYNAMIC_OBSTACLE), b.t, b.t)
    assert b.run(0.1, pc=(0, 0)).fsm.state == State.FOLLOW


def test_person_ages_and_1_s_history():
    b = Bench()
    b.run(3.0)
    h = b.n.odom_history()
    assert 1.1e9 <= h[-1].t_ns - h[0].t_ns <= 1.2e9
    b.n.receive_cmd(TrackingCmd(0, 0, b.t, Person(1, 0, 0, 0, 0.0, "person_back", False)), b.t)
    e = b.run(1.0)
    assert e.person.age == pytest.approx(1.0) and e.person.predicted


class FixedNav(Navigation):
    def __init__(self, out):
        self.out, self.seen = out, []

    def tick(self, scan, depth, odom, state):
        self.seen.append((odom, state))
        if self.out is None:
            raise RuntimeError("failure")
        return self.out


def test_replaceable_navigation_drives_and_sees_the_state():
    nav = FixedNav(NavOutput(Mode.OVERRIDE, cmd=(0.05, 0.4)))
    e = Bench(Engine(nav)).run(0.3, pc=(0.1, 0.0))
    assert (e.final_cmd.vx, e.final_cmd.w, e.safety.mode) == (0.05, 0.4, Mode.OVERRIDE)
    assert nav.seen[-1][0] is not None and nav.seen[-1][1].fsm.state == State.FOLLOW


def test_failing_navigation_stops_after_300_ms():
    nav = FixedNav(NavOutput())
    b = Bench(Engine(nav))
    b.run(0.3, pc=(0.1, 0.0))
    nav.out = None
    assert b.run(0.25, pc=(0.1, 0.0)).final_cmd.vx == 0.1
    e = b.run(0.15, pc=(0.1, 0.0))
    assert (e.final_cmd.vx, e.final_cmd.source) == (0.0, "navigation_silent")


def test_navigation_events_reach_the_fsm():
    nav = FixedNav(NavOutput(events=[Event(EventType.CORNER_LIDAR, {"x": 4.0, "y": 0.0})]))
    e = Bench(Engine(nav)).run(0.05, pc=(0.1, 0.0), events=[EventType.PERSON_LOST])
    assert e.fsm.state == State.APPROACH and e.corners.far == (4.0, 0.0) and e.final_cmd.vx == 0


def test_odd_values_do_not_break_the_state():
    nav = FixedNav(NavOutput(Mode.LIMIT, v_max=float("inf"),
                                   events=[Event(EventType.CORNER_LIDAR, {"x": float("nan"), "y": 0})]))
    n = Engine(nav)
    e = Bench(n).run(0.1, pc=(0.1, 0.0))
    assert e.safety.v_max is None and e.final_cmd.vx == 0 and e.corners.far is None
    pr.pack_state(e, n.odom_history(), 1)


def test_core_does_not_import_ros():
    code = ("import sys, robot_core.core.engine, robot_core.app; "
              "assert not [m for m in sys.modules if m.split('.')[0] in ('rclpy', 'numpy')]")
    root = Path(__file__).resolve().parents[2]
    subprocess.run([sys.executable, "-c", code], cwd=root, check=True)
