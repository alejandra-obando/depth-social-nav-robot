"""Joins the engine with the I/O (TCP control, voice, cameras). Used by the ROS adapter and the simulated one."""
from __future__ import annotations

import json
import logging
from collections import deque

from . import protocol as p
from .core.engine import Engine
from .core.fsm import CAMERA, CAMERA_FINE
from .core.state import Pose, State

PERIOD = 0.05       # main loop at 20 Hz
log = logging.getLogger("robot_core")


class Robot:
    def __init__(self, server, voice, cameras=None, engine: Engine | None = None, log_path: str | None = None,
                 cloud=None):
        self.server, self.voice, self.cameras = server, voice, cameras
        self.cloud = cloud                 # CloudRecorder or None (depth recording for the video)
        self.engine = engine or Engine()
        self._seq = 0
        self._voices = deque(maxlen=8)     # they travel in every STATE: losing one does not lose the phrase
        self._n_voice = 0
        self._previous = None
        self._t_summary = 0
        self._log = open(log_path, "a", buffering=1) if log_path else None

    def odom(self, t_ns: int, x: float, y: float, yaw: float) -> None:
        self.engine.receive_odom(Pose(t_ns, x, y, yaw))

    def step(self, t_ns: int) -> tuple[float, float]:
        """One tick: returns the (vx, w) to publish."""
        for kind, payload, t_rx in self.server.received():
            try:
                if kind == p.CMD:
                    self.engine.receive_cmd(p.unpack_cmd(payload), t_rx)
                elif kind == p.EVENT:
                    self.engine.receive_event(*p.unpack_event(payload), t_rx)
            except p.ProtocolError as e:
                log.warning("invalid message from the PC: %s", e)
        depth = self.cameras.depth() if self.cameras is not None else None
        if depth is not None:
            self.engine.receive_depth(depth)

        out = self.engine.tick(t_ns)
        e = out.state
        for v in out.voices:
            self.voice.say(v)
            self._n_voice += 1
            self._voices.append((self._n_voice, v))
        if self.cameras is not None:
            fine = e.fsm.state == State.GUIDE and self.engine.navigation.fine_tuning
            self.cameras.select(*(CAMERA_FINE if fine else CAMERA[e.fsm.state]))
        self._seq += 1
        odom = self.engine.odom_history()
        if self.cloud is not None and depth is not None and odom:
            self.cloud.save(depth, odom[-1], e.fsm.state.value, self.engine.last_scan)
        self.server.publish(p.pack_state(e, odom, self._seq, self._voices))
        self._note(e, odom, t_ns)
        return e.final_cmd.vx, e.final_cmd.w

    def close(self) -> None:
        self.server.close()
        if self.cameras is not None:
            self.cameras.close()
        if self.cloud is not None:
            self.cloud.close()
        if self._log:
            self._log.close()

    def _note(self, e, odom, t_ns):
        key = (e.fsm.state, e.fsm.frozen)
        if key != self._previous:
            log.info("FSM: %s%s", e.fsm.state.value, " (frozen, no link)" if e.fsm.frozen else "")
            self._previous = key
        if t_ns - self._t_summary >= 2_000_000_000:
            self._t_summary = t_ns
            h = e.health
            log.info("%s cmd=(%.3f, %.3f) source=%s cmd_age=%s odom=%s latency=%s ms discarded=%d",
                     e.fsm.state.value, e.final_cmd.vx, e.final_cmd.w, e.final_cmd.source,
                     _sec(h.cmd_age), _sec(h.odom_age),
                     "-" if h.latency_ms is None else f"{h.latency_ms:.0f}", self.engine.discarded)
        if self._log:
            self._log.write(json.dumps(p.state_to_dict(e, odom[-1:], self._seq)) + "\n")


def _sec(v):
    return "-" if v is None else f"{v:.2f}s"
