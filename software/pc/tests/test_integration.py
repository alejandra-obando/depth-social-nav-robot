"""Integrated test without a robot, everything over real TCP:

    streamer_simulator (drawn tag) ──video──► follow.Live ◄──control──► simulated robot_core

The simulated robot moves its odometry with the cmd that comes out of the arbiter, and the camera draws the
person seen from that pose: closed loop. Takes about 25 s.
"""
import socket
import threading
import time

import numpy as np
import pytest

import protocol as p
import streamer_simulator as sim
from follow import Live, replay
from robot_core import protocol as pr
from robot_core.app import Robot
from robot_core.core.events import EventType
from robot_core.core.state import GlobalState, Person, Pose, State
from robot_core.server import ControlServer
from robot_core.sim_adapter import SimLoop
from synthetic_scene import draw
from tracking import Config


# ------------------------------------------------------------------ twin protocols
def test_the_twin_protocols_match():
    for name in ("STATE", "CMD", "EVENT", "DEPTH", "CAM_SELECT", "CONTROL_PORT"):
        assert getattr(p, name) == getattr(pr, name)
    assert p.CONTROL_VERSION == pr.VERSION
    person = {"x": 1.0, "y": 2.0, "vx": 0.1, "vy": 0.0, "age": 0.2, "role": "person_back",
              "predicted": True}
    msg = p.pack_cmd(0.1, -0.2, 123, person)
    assert p.unpack_header(msg)[0] == pr.CMD
    c = pr.unpack_cmd(msg[p.HEADER_LEN:])
    assert (c.vx, c.w, c.t_capture_ns, c.person) == (0.1, -0.2, 123, Person(**person))
    msg = p.pack_event("CORNER_SEEN", 9, {"role": "far_corner", "x": 1, "y": 2})
    ev, t = pr.unpack_event(msg[p.HEADER_LEN:])
    assert ev.type == EventType.CORNER_SEEN and t == 9 and ev.data["x"] == 1
    msg = pr.pack_state(GlobalState(t_ns=5, person=Person(**person)), [Pose(4, 1.0, 2.0, 0.5)], 7)
    assert p.unpack_header(msg)[0] == p.STATE
    e = p.unpack_state(msg[p.HEADER_LEN:])
    assert (e["seq"], e["fsm"]["state"], e["odom"], e["person"]) == (7, "FOLLOW", [[4, 1.0, 2.0, 0.5]], person)
    assert pr.pack_cam_select(3, 12, 25) == p.pack_cam_select(3, 12, 25)


@pytest.mark.parametrize("payload", [
    b"", b"[1]", b"{}", b'{"vx":"a","w":0,"t_capture_ns":1}', b'{"vx":NaN,"w":0,"t_capture_ns":1}',
    b'{"vx":0,"w":0,"t_capture_ns":1.5}', b'{"vx":0,"w":0,"t_capture_ns":1,"person":3}', b"\xff"])
def test_invalid_cmd(payload):
    with pytest.raises(pr.ProtocolError):
        pr.unpack_cmd(payload)


def test_invalid_event():
    for payload in (b'{"event":"NO","t_capture_ns":1}', b'{"event":"PERSON_SEEN"}'):
        with pytest.raises(pr.ProtocolError):
            pr.unpack_event(payload)


# ------------------------------------------------------------------ full loop
class FakeVoice:
    def __init__(self):
        self.said = []

    def say(self, name):
        self.said.append((time.monotonic(), name))

    def names(self):
        return [n for _, n in self.said]


class SimulatedVideo:
    """The streamer_simulator in a thread, with a switch to cut the 'network'."""

    def __init__(self, scene):
        self.scene = scene
        self.cut = False
        self.srv = socket.socket()
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(("127.0.0.1", 0))
        self.srv.listen(4)
        self.port = self.srv.getsockname()[1]
        threading.Thread(target=self._accept, daemon=True).start()

    def _source(self):
        for frame in sim.synthetic_source(self.scene, 25.0, 50):
            while self.cut:
                time.sleep(0.02)
            yield frame

    def _accept(self):
        while True:
            try:
                cli, _ = self.srv.accept()
            except OSError:
                return
            threading.Thread(target=sim.serve, args=(cli, self._source()), daemon=True).start()


class World:
    def __init__(self, record):
        self.person = None
        self.voice = FakeVoice()
        self.robot = Robot(ControlServer(0, "127.0.0.1"), self.voice)
        self.loop = SimLoop(self.robot)
        self.video = SimulatedVideo(lambda: draw(self.person and self.person(), self.loop.pose()))
        self.pc = Live("127.0.0.1", Config(), self.video.port, self.robot.server.port, record,
                       quiet=True)
        self.stop = threading.Event()
        self.cut = False
        self.threads = [threading.Thread(target=self.loop.run, daemon=True),
                        threading.Thread(target=self._pc, daemon=True)]

    def _pc(self):
        self.pc.start()
        while not self.stop.is_set():
            if self.cut:                    # no network: the PC neither receives video nor sends anything
                time.sleep(0.02)
            else:
                self.pc.step(0.05)

    def cut_network(self, cut):
        self.cut = self.video.cut = cut

    @property
    def state(self):
        return self.robot.engine.state

    def wait(self, condition, limit, what):
        end = time.monotonic() + limit
        while time.monotonic() < end:
            if condition():
                return
            time.sleep(0.02)
        e = self.state
        pytest.fail(f"did not happen in {limit} s: {what} (FSM {e.fsm.state.value}, cmd {e.final_cmd})")

    def distance(self):
        x, y, _ = self.loop.pose()
        return float(np.hypot(self.person()[0] - x, self.person()[1] - y))

    def __enter__(self):
        for h in self.threads:
            h.start()
        return self

    def __exit__(self, *_):
        self.stop.set()
        self.threads[1].join(timeout=3)
        self.pc.close()
        self.loop.stop()
        self.threads[0].join(timeout=3)
        self.robot.close()
        self.video.srv.close()


def test_full_loop(tmp_path):
    recording = str(tmp_path / "rec")
    with World(recording) as m:
        # No person: link alive and cmd (0, 0).
        m.wait(lambda: m.state.final_cmd.source == "TRACKING", 8, "PC-robot link")
        time.sleep(1.5)
        assert m.state.final_cmd.vx == 0 and m.state.final_cmd.w == 0 and m.loop.pose() == (0, 0, 0)
        assert m.voice.names() == []

        # Person walking at 0.12 m/s: the robot follows them.
        t0 = time.monotonic()
        m.person = lambda: (1.1 + 0.12 * min(time.monotonic() - t0, 6.0), 0.15)   # starts under 1.2 m: no warning
        m.wait(lambda: m.state.final_cmd.vx > 0.05, 4, "the robot moves forward")
        time.sleep(6.0)
        assert m.state.fsm.state == State.FOLLOW and 0.8 < m.distance() < 1.5
        assert m.state.person is not None and m.state.person.role == "person_back"
        assert m.voice.names() == ["ready_follow"]
        here = m.person()

        # Short occlusion.
        m.person = None
        m.wait(lambda: m.state.fsm.state == State.LOST, 2, "LOST")
        time.sleep(0.4)
        m.person = lambda: here
        m.wait(lambda: m.state.fsm.state == State.FOLLOW, 2, "recovers")
        assert m.voice.names() == ["ready_follow", "found"]

        # Long occlusion: voice and sweep without moving forward.
        m.person = None
        m.wait(lambda: "lost" in m.voice.names(), 4, "search voice")
        time.sleep(0.8)
        assert m.state.final_cmd.vx == 0 and abs(m.state.final_cmd.w) > 0.2
        x, y, yaw = m.loop.pose()
        ahead = (x + 1.2 * np.cos(yaw), y + 1.2 * np.sin(yaw))
        m.person = lambda: ahead
        m.wait(lambda: m.state.fsm.state == State.FOLLOW, 3, "recovers after sweeping")
        assert m.voice.names()[-1] == "found"

        # 4 s network cut.
        time.sleep(0.5)
        m.cut_network(True)
        time.sleep(0.45)
        assert (m.state.final_cmd.vx, m.state.final_cmd.w) == (0, 0) and not m.state.fsm.frozen
        m.wait(lambda: "no_link" in m.voice.names(), 2.5, "no-connection voice")
        time.sleep(1.5)
        assert m.state.fsm.frozen and m.state.fsm.state == State.FOLLOW
        m.cut_network(False)
        m.wait(lambda: not m.state.fsm.frozen and m.state.final_cmd.source == "TRACKING",
               4, "resumes")
        time.sleep(1.0)
        assert m.state.fsm.state == State.FOLLOW and m.voice.names().count("no_link") == 1

    # The recording is replayed without a robot and reproduces the losses.
    decisions = replay(recording, Config(), quiet=True)
    events = [e for d in decisions for e in d["events"]]
    assert len(decisions) > 300
    assert events.count("PERSON_LOST") >= 2 and events.count("PERSON_SEEN") >= 3
    assert max(d["vx"] for d in decisions) > 0.05
