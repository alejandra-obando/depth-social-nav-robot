"""Logic of the person tracking (docs/architecture_v2.md §8). No sockets, no cameras.

`Follower.process()` receives, for every frame, the person's tags (one per leg) and the last
STATE, and returns the (vx, w), the events and the estimate of the person.

The PC does not set states: it looks at the FSM state that arrives in STATE and emits events. If the
state does not match what it sees (e.g. after a network cut), it repeats the event.

  presence:   NEVER ──3 frames in a row──> SEEN ──t_lost without a tag──> LOST
              LOST ──3 frames in a row, or one tag closer than 1 m to the prediction──> SEEN

Without ever having seen the person the cmd is (0, 0): the robot neither moves nor searches.

It also reports what the cameras see for the corner manoeuvre (the robot drives it, not the PC):
CORNER_SEEN when a corner tag is close, PERSON_BEHIND when, at the end, the rear camera sees the
person behind, and PERSON_NOT_BEHIND if on the way back it stops seeing them close.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field, fields, replace
from pathlib import Path

import numpy as np
import yaml

from estimation import CameraMount, LegFusion, OdomHistory, PersonKalman, polar, to_odom, wrap

HERE = Path(__file__).resolve().parent
ROLE = "person_back"
ROLE_BEHIND = "person_chest"        # the tag the rear camera sees
DT_MAX = 0.1               # a video gap does not count as absence nor speeds up the ramps
STATE_STALE_S = 0.5        # without a STATE more recent than this, no motion is sent


@dataclass(frozen=True)
class Params:
    d_target: float = 0.9
    d_warn: float = 1.2
    d_max: float = 1.5
    d_near: float = 1.1
    d_min: float = 0.55
    v_max: float = 0.19
    w_max: float = 1.0
    kp_distance: float = 0.6
    k_person: float = 0.8
    kp_heading: float = 1.4
    heading_deadband: float = 0.04
    accel_v: float = 0.35
    brake_v: float = 0.8
    accel_w: float = 3.0
    t_lost: float = 0.4
    confirm_frames: int = 3
    d_recover: float = 1.0
    t_advance: float = 1.5
    advance_factor: float = 0.5
    d_advance_min: float = 0.6
    turn_threshold: float = 0.07
    side_threshold: float = 0.14
    lead: float = 0.35
    sweep: float = 1.75
    sweep_back: float = 1.05
    sweep_max: float = 2.6
    w_search: float = 0.4


@dataclass(frozen=True)
class CornerParams:
    roles: tuple = ("far_corner",)               # phase 1: corners that are reported
    trigger: float = 1.8         # [m] from base_link: closer than this, CORNER_SEEN
    arrival_roles: tuple = ("start_corner",)     # GUIDE: arrival tags that are reported
    arrival_trigger: float = 3.0  # [m]
    behind: float = 1.8          # [m] to the rear camera: the person is already behind
    t_behind: float = 1.0        # [s] seeing them in a row
    t_not_behind: float = 2.0    # [s] in GUIDE without seeing them close -> PERSON_NOT_BEHIND
    require_behind: bool = True  # False (emergency, if the rear camera fails): guide without looking back
    t_blind_wait: float = 5.0    # [s] of waiting before starting when it does not look back


@dataclass(frozen=True)
class Config:
    params: Params = field(default_factory=Params)
    corner: CornerParams = field(default_factory=CornerParams)
    camera: CameraMount = field(default_factory=CameraMount)
    min_margin: float = 30.0


def load_config(path: str | Path = HERE / "tracking.yaml") -> Config:
    d = yaml.safe_load(Path(path).read_text()) or {}
    s = d.get("tracking", {})
    unknown = set(s) - {f.name for f in fields(Params)}
    if unknown:
        raise ValueError(f"unknown parameters in {path}: {sorted(unknown)}")
    corner = dict(d.get("corner", {}))
    for key in ("roles", "arrival_roles"):
        if key in corner:
            corner[key] = tuple(corner[key])
    return Config(Params(**s), CornerParams(**corner), CameraMount(**d.get("camera_d415", {})),
                  float(d.get("detection", {}).get("min_margin", 30.0)))


@dataclass
class Output:
    vx: float = 0.0
    w: float = 0.0
    events: list = field(default_factory=list)     # event names
    data: dict = field(default_factory=dict)       # {event: data} for those that carry data
    corner: float | None = None                    # [m] from base_link to the reported corner
    person: dict | None = None                     # estimate in odom for the CMD
    mode: str = "idle"                             # idle | follow | advance | search (debugging)
    presence: str = "NEVER"
    side: float = 0.0                              # where it searches: +1 left, -1 right
    distance: float | None = None                  # [m] estimated from base_link
    heading: float | None = None                   # [rad]


class FollowControl:
    """FOLLOW: keeps d_target while pointing at where the person is (Gockley et al. 2007)."""

    def __init__(self, p: Params):
        self.p = p

    def __call__(self, d: float, heading: float, v_person: float) -> tuple[float, float]:
        p = self.p
        # The anticipation fades out when approaching d_target - 0.2 so as not to push the person.
        weight = min(max((d - (p.d_target - 0.2)) / 0.2, 0.0), 1.0)
        v = p.kp_distance * (d - p.d_target) + weight * p.k_person * max(v_person - 0.03, 0.0)
        v *= max(0.0, np.cos(heading)) ** 2         # turn first, then drive
        if d < p.d_min:
            v = 0.0
        error = max(abs(heading) - p.heading_deadband, 0.0) * np.sign(heading)
        return float(np.clip(v, 0.0, p.v_max)), float(np.clip(p.kp_heading * error, -p.w_max, p.w_max))


class Search:
    """LOST: estimates which side the person went to and searches there first.

    At the moment of the loss, the side comes from how the bearing to them was turning (from where they
    were last seen to where the Kalman predicts them); if that says nothing, from which side of the
    image they were on.
    """

    def __init__(self, p: Params):
        self.p = p
        self.reset()

    def reset(self) -> None:
        self.side = 0.0                 # +1 left, -1 right; 0 not started
        self.sure = False               # there is evidence of where they went
        self.centre = 0.0               # heading in odom towards where they were predicted
        self._leg = 0
        self._turned = 0.0              # yaw accumulated relative to `centre`, not wrapped
        self._yaw: float | None = None

    def __call__(self, tau: float, t_ns: int, pose, kalman, t_seen: int, distance: float,
                 heading: float) -> tuple[str, float, float]:
        """(mode, v, w) with the person lost `tau` s ago in LOST."""
        p = self.p
        if not self.side:
            self._start(pose, kalman.position(t_seen), kalman.position(t_seen + int(p.t_advance * 1e9)))
        if tau >= p.t_advance:
            return "search", 0.0, self._sweep(pose)
        v = 0.0
        if distance > p.d_advance_min:
            v = p.advance_factor * p.v_max * max(0.0, np.cos(heading)) ** 2
        w = p.kp_heading * self._towards(pose, kalman.position(t_ns))
        return "advance", v, float(np.clip(w, -p.w_search, p.w_search))

    def _start(self, pose, last, prediction) -> None:
        p = self.p
        self.reset()
        last_heading = polar(pose, last)[1]
        pred_heading = polar(pose, prediction)[1]
        turn = wrap(pred_heading - last_heading)
        if abs(turn) > p.turn_threshold:
            self.side, self.sure = float(np.sign(turn)), True
        elif abs(last_heading) > p.side_threshold:
            self.side, self.sure = float(np.sign(last_heading)), True
        else:                           # hidden straight ahead: nobody knows
            self.side = float(np.sign(turn or last_heading)) or 1.0
        self.centre = wrap(pose[2] + float(np.clip(pred_heading, -np.pi / 2, np.pi / 2)))

    def _towards(self, pose, prediction) -> float:
        """First t_advance s: heading to turn, a little beyond the prediction on the exit side."""
        heading = polar(pose, prediction)[1]
        return wrap(heading + self.side * self.p.lead) if self.sure else heading

    def _sweep(self, pose) -> float:
        """Afterwards: standing still, first sweeps `sweep` towards the exit side, comes back `sweep_back`
        towards the other and then alternates ±sweep_max. Returns w."""
        p = self.p
        if self._yaw is None:
            self._turned = wrap(pose[2] - self.centre)
        else:
            self._turned += wrap(pose[2] - self._yaw)
        self._yaw = pose[2]
        while True:
            if self._leg == 0:
                goal = self.side * p.sweep
            elif self._leg == 1:
                goal = -self.side * p.sweep_back
            else:
                goal = self.side * p.sweep_max * (1 if self._leg % 2 == 0 else -1)
            if abs(goal - self._turned) >= 0.12:
                return float(np.sign(goal - self._turned) * p.w_search)
            self._leg += 1


class CornerWatch:
    """Confirms corner tags (3 consistent frames), locks on the first one that is close (the closest
    if there are several) and reports its position in odom while it sees it. After 3 s without seeing
    it, it lets go: the robot may have ignored it (it is the arrival one) and the other corner's tag
    must be reportable."""

    def __init__(self, p: CornerParams, camera: CameraMount):
        self.p, self.camera = p, camera
        self.reset()

    def reset(self) -> None:
        self.target: int | None = None            # ID of the locked tag
        self.position: np.ndarray | None = None
        self._seen: dict[int, tuple] = {}         # id -> (frames, t, position, role)
        self._t_report = -10 ** 18

    def __call__(self, t_ns: int, pose, tags) -> dict | None:
        """`tags`: [(id, role, x_cam, z_cam)]. Returns the CORNER_SEEN data when it is time to report."""
        now = []
        for i, role, x, z in tags:
            if role not in self.p.roles:
                continue
            pos = to_odom(pose, self.camera.to_base(x, z))
            n, t, previous, _ = self._seen.get(i, (0, 0, pos, role))
            if t_ns - t > 500_000_000 or np.linalg.norm(pos - previous) > 0.4:
                n = 0
            if n:
                pos = previous + 0.3 * (pos - previous)
            self._seen[i] = (n + 1, t_ns, pos, role)
            now.append(i)
        if self.target is not None and t_ns - self._seen[self.target][1] > 3_000_000_000:
            self.target = self.position = None
        if self.target is None:
            close = [(polar(pose, self._seen[i][2])[0], i) for i in now if self._seen[i][0] >= 3]
            if close and min(close)[0] <= self.p.trigger:
                self.target = min(close)[1]
        if self.target is None:
            return None
        if self.target in now:
            self.position = self._seen[self.target][2]
            if t_ns - self._t_report >= 200_000_000:
                self._t_report = t_ns
                return {"role": self._seen[self.target][3], "x": round(float(self.position[0]), 3),
                        "y": round(float(self.position[1]), 3)}
        return None


class BehindWatch:
    """The person is behind: the rear camera sees them close for t_behind in a row."""

    def __init__(self, p: CornerParams):
        self.p = p
        self.reset()

    def reset(self) -> None:
        self._since: int | None = None
        self._last = 0

    def near(self, distances) -> bool:
        return any(d <= self.p.behind for d in distances)

    def __call__(self, t_ns: int, distances) -> bool:
        """`distances`: [m] to each chest tag seen in this rear frame."""
        if not self.near(distances):
            return False
        if self._since is None or t_ns - self._last > 300_000_000:
            self._since = t_ns
        self._last = t_ns
        return t_ns - self._since >= self.p.t_behind * 1e9


class Follower:
    NEVER, SEEN, LOST = "NEVER", "SEEN", "LOST"

    def __init__(self, config: Config | None = None):
        self.config = config or Config()
        self.p = self.config.params
        self.odom = OdomHistory()
        self.control = FollowControl(self.p)
        self.search = Search(self.p)
        self.fusion = LegFusion()
        c = self.config.corner
        self.corner = CornerWatch(c, self.config.camera)
        self.arrival = CornerWatch(replace(c, roles=c.arrival_roles, trigger=c.arrival_trigger),
                                   self.config.camera)
        self.behind = BehindWatch(self.config.corner)
        self.reset()

    def reset(self) -> None:
        self.presence = self.NEVER
        self.kalman = PersonKalman(horizon_s=self.p.t_advance)
        self.absence = 0.0
        self._streak: list = []                # detections in a row to (re)acquire
        self._rejections = 0
        self._t_seen = 0
        self._t_prev: int | None = None
        self._odom_resets = self.odom.resets
        self._v = self._w = 0.0
        self._emitted: dict[str, int] = {}
        self._distances: deque = deque()
        self._t_far = 0.0
        self.far = False
        self.search.reset()
        self.fusion.reset()
        self.corner.reset()
        self.arrival.reset()
        self.behind.reset()
        self._t_wait: int | None = None        # entry into WAIT_PERSON
        self._t_behind: int | None = None      # last time they were behind in GUIDE

    # ------------------------------------------------------------------
    def process(self, t_ns: int, measurement: dict[int, tuple[float, float]] | None, state: dict | None,
                state_age: float = 0.0, has_image: bool = True, corners=(),
                rear=None) -> Output:
        """One frame. `measurement` = {id: (x_cam, z_cam)} of the person's tags seen, or None; `state` = last
        STATE and `state_age` the seconds since it arrived; `has_image` False if the frame is not from the
        D415 (it does not count as absence). `corners`: [(id, role, x_cam, z_cam)] seen by the D415;
        `rear`: distances to the chest tags if the frame is from the C270, otherwise None."""
        if state is not None:
            self.odom.add(state["odom"])
        if self.odom.resets != self._odom_resets:
            self.reset()
        dt = 0.0 if self._t_prev is None else min(max((t_ns - self._t_prev) / 1e9, 0.0), DT_MAX)
        self._t_prev = t_ns
        s = Output()
        fsm = state["fsm"] if state is not None and state_age <= STATE_STALE_S else None
        frame_pose = self.odom.pose_at(t_ns)
        seen = False
        if has_image and frame_pose is not None:
            if not measurement:
                self._no_tag(t_ns, dt, s)
            else:
                points = {i: to_odom(frame_pose, self.config.camera.to_base(*m)) for i, m in measurement.items()}
                distance = float(np.mean([np.hypot(*m) for m in measurement.values()]))
                seen = self._with_tag(t_ns, self.fusion(t_ns, points), distance, s)
        pose = self.odom.last()
        name = fsm["state"] if fsm else None

        # Repeat the event if the FSM does not match what is seen.
        if self.presence == self.LOST and name == "FOLLOW":
            self._emit("PERSON_LOST", t_ns, s)
        elif self.presence == self.SEEN and name == "LOST":
            self._emit("PERSON_SEEN", t_ns, s)

        if self.kalman.initialised and pose is not None:
            pred = self.kalman.position(t_ns)
            s.distance, s.heading = polar(pose, pred)
            v = self.kalman.velocity()
            s.person = {"x": round(float(pred[0]), 3), "y": round(float(pred[1]), 3),
                        "vx": round(float(v[0]), 3), "vy": round(float(v[1]), 3),
                        "age": round(max(t_ns - self._t_seen, 0) / 1e9, 3), "role": ROLE,
                        "predicted": not seen}
        self._watch_distance(t_ns, dt, name, seen, s)

        goal = None                                      # (v, w); None: no reliable basis, stop now
        active = fsm is not None and not fsm["frozen"] and name in ("FOLLOW", "LOST")
        # The odometry has to be recent relative to the frame.
        if active and frame_pose is not None and s.distance is not None:
            if self.presence == self.SEEN:
                s.mode = "follow"
                direction = pred - np.array(pose[:2])
                v_person = float(self.kalman.velocity() @ direction / max(np.linalg.norm(direction), 1e-6))
                goal = self.control(s.distance, s.heading, v_person)
            elif self.presence == self.LOST:
                tau = float(fsm["t_in_state"]) if name == "LOST" else 0.0
                s.mode, *goal = self.search(tau, t_ns, pose, self.kalman, self._t_seen,
                                            s.distance, s.heading)
        self._watch_manoeuvre(t_ns, frame_pose if has_image else None, name, corners, rear, s)
        self._ramp(s, goal, dt)
        s.presence, s.side = self.presence, self.search.side
        return s

    # ------------------------------------------------------------------
    def _no_tag(self, t_ns: int, dt: float, s: Output) -> None:
        self._streak.clear()
        if self.presence != self.SEEN:
            return
        self.absence += dt
        if self.absence >= self.p.t_lost - 1e-6:
            self.presence = self.LOST
            self.far = False
            self._emit("PERSON_LOST", t_ns, s, force=True)

    def _with_tag(self, t_ns: int, z: np.ndarray, distance: float, s: Output) -> bool:
        """True if the measurement was used for the person."""
        p = self.p
        if self.presence == self.SEEN:
            self.absence = 0.0
            if not self.kalman.update(t_ns, z, distance):
                self._rejections += 1
                if self._rejections < p.confirm_frames:
                    return False
                self.kalman.init(t_ns, z, distance)       # it insists somewhere else: it is there
            self._rejections = 0
            self._t_seen = t_ns
            return True
        # Acquisition or recovery: consecutive frames consistent with each other.
        if self._streak and np.linalg.norm(z - self._streak[-1]) > 0.5:
            self._streak.clear()
        self._streak.append(z)
        close = (self.presence == self.LOST and self.kalman.initialised
                 and np.linalg.norm(z - self.kalman.position(t_ns)) < p.d_recover)
        if not close and len(self._streak) < p.confirm_frames:
            return False
        if not (close and self.kalman.update(t_ns, z, distance)):
            self.kalman.init(t_ns, z, distance)
        self.presence = self.SEEN
        self.absence, self._rejections = 0.0, 0
        self.search.reset()
        self._streak.clear()
        self._distances.clear()
        self._t_seen = t_ns
        self._emit("PERSON_SEEN", t_ns, s, force=True)
        return True

    def _watch_manoeuvre(self, t_ns: int, frame_pose, name: str | None, corners, rear,
                         s: Output) -> None:
        if name is None:
            return
        # Each phase has its own tag: the far corner one on the way out and the arrival one on the way back (GUIDE).
        watch = (self.arrival if name == "GUIDE" else
                 self.corner if name in ("FOLLOW", "LOST", "APPROACH") else None)
        for other in (self.corner, self.arrival):
            if other is not watch:
                other.reset()
        # The person leads the robot to the corner: without ever having seen them it goes nowhere.
        if watch is not None and frame_pose is not None and self.presence != self.NEVER:
            data = watch(t_ns, frame_pose, corners)
            if data:
                s.data["CORNER_SEEN"] = data
                s.events.append("CORNER_SEEN")
        self._watch_behind(t_ns, name, rear, s)
        pose = self.odom.last()
        if watch is not None and watch.position is not None and pose is not None:
            s.corner = polar(pose, watch.position)[0]

    def _watch_behind(self, t_ns: int, name: str, rear, s: Output) -> None:
        p = self.config.corner
        if name != "WAIT_PERSON":
            self.behind.reset()
            self._t_wait = None
        if name != "GUIDE":
            self._t_behind = None
        if name == "WAIT_PERSON":
            if self._t_wait is None:
                self._t_wait = t_ns
            if p.require_behind:
                ready = rear is not None and self.behind(t_ns, rear)
            else:
                ready = t_ns - self._t_wait >= p.t_blind_wait * 1e9
            if ready:
                self._emit("PERSON_BEHIND", t_ns, s)
        elif name == "GUIDE" and p.require_behind:
            # Checked on every frame: if the rear frames stop arriving, the robot also waits for them.
            if self._t_behind is None or (rear is not None and self.behind.near(rear)):
                self._t_behind = t_ns
            elif t_ns - self._t_behind >= p.t_not_behind * 1e9:
                self._emit("PERSON_NOT_BEHIND", t_ns, s)

    def _watch_distance(self, t_ns: int, dt: float, name: str | None, seen: bool, s: Output) -> None:
        """PERSON_FAR: more than 1.2 m and growing (or more than 1.5 m). PERSON_NEAR when back."""
        p = self.p
        if self.presence != self.SEEN or s.distance is None or name != "FOLLOW":
            self._distances.clear()
            self._t_far = 0.0
            return
        if not seen:
            return
        self._distances.append((t_ns, s.distance))
        while t_ns - self._distances[0][0] > 800_000_000:
            self._distances.popleft()
        t0, d0 = self._distances[0]
        growing = t_ns - t0 >= 400_000_000 and s.distance - d0 > 0.03
        if (s.distance > p.d_warn and growing) or s.distance > p.d_max:
            self._t_far += dt
        else:
            self._t_far = 0.0
        if self._t_far >= 0.2:
            self.far = True
            self._emit("PERSON_FAR", t_ns, s, every=1.0)
        elif self.far and s.distance < p.d_near:
            self.far = False
            self._emit("PERSON_NEAR", t_ns, s, force=True)

    def _emit(self, event: str, t_ns: int, s: Output, every: float = 0.25, force: bool = False) -> None:
        if force or t_ns - self._emitted.get(event, -10 ** 18) >= every * 1e9:
            self._emitted[event] = t_ns
            if event not in s.events:
                s.events.append(event)

    def _ramp(self, s: Output, goal, dt: float) -> None:
        p = self.p
        if goal is None:                # no reliable state or nothing to do: stop now
            self._v = self._w = 0.0
        else:
            v, w = goal
            self._v += float(np.clip(v - self._v, -p.brake_v * dt, p.accel_v * dt))
            self._w += float(np.clip(w - self._w, -p.accel_w * dt, p.accel_w * dt))
        s.vx = float(np.clip(self._v, 0.0, p.v_max))
        s.w = float(np.clip(self._w, -p.w_max, p.w_max))
