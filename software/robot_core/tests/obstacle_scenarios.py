"""Full diagonal (phase 1 + phase 2) with several static obstacles, on the kinematic world of
test_core_integration.  The person walks ahead around the obstacles in phase 1 and behind the robot
in phase 2.  Run as a script to print metrics and save one trajectory plot per scenario:

    cd software && pc/.venv/bin/python -m robot_core.tests.obstacle_scenarios [out_dir]
"""
from __future__ import annotations

import dataclasses
import math
from dataclasses import dataclass, field

from robot_core.core.state import State
from robot_core.tests import test_core_integration as integ
from robot_core.tests.test_core_integration import DT, World

HALF_WIDTH = 0.153                      # robot half width [m]
PERSON_SPEED = 0.35                  # [m/s]
CORNER_DETECTION = 1.8             # the PC announces the corner tag closer than this [m]


@dataclass
class Walker:
    """Someone who walks across the room, back and forth between `a` and `b` (not the followed person).
    Like a real person: stops if the robot is closer than `near`, and turns back after `patience` s."""
    a: tuple
    b: tuple
    speed: float = 0.8                # [m/s]
    phases: tuple = ("out", "back")    # when it walks: phase 1 (FOLLOW/LOST/APPROACH) and/or phase 2
    offset: float = 0.0            # [0, 1): where on a -> b it starts
    stop_at: tuple | None = None  # (x, y, seconds): stops there once, that long (stands in front)
    near: float = 0.45
    patience: float = 3.0
    trigger: float | None = None   # waits at `a` until the robot is this close to the middle of a-b:
                                    # then it crosses right in front of the robot
    once: bool = False           # crosses once and stays at `b` (does not come back)

    def __post_init__(self):
        self.pos = (self.a[0] + (self.b[0] - self.a[0]) * self.offset,
                    self.a[1] + (self.b[1] - self.a[1]) * self.offset)
        self.meta, self.waiting, self.still = self.b, 0.0, None

    def step(self, robot, phase):
        if phase not in self.phases:
            return
        if self.trigger is not None:
            mx, my = (self.a[0] + self.b[0]) / 2, (self.a[1] + self.b[1]) / 2
            if math.hypot(robot[0] - mx, robot[1] - my) > self.trigger:
                return
            self.trigger = None
        if self.still is not None:                         # standing still on purpose
            self.still -= DT
            if self.still > 0:
                return
            self.stop_at, self.still = None, None
        dx, dy = self.meta[0] - self.pos[0], self.meta[1] - self.pos[1]
        d = math.hypot(dx, dy)
        step = self.speed * DT
        nxt = (self.meta if d <= step else (self.pos[0] + dx / d * step, self.pos[1] + dy / d * step))
        if math.hypot(nxt[0] - robot[0], nxt[1] - robot[1]) < self.near:
            self.waiting += DT                            # does not walk into the robot
            if self.waiting >= self.patience:
                self.meta, self.waiting = (self.a if self.meta == self.b else self.b), 0.0
            return
        self.waiting = 0.0
        if self.stop_at and math.hypot(nxt[0] - self.stop_at[0], nxt[1] - self.stop_at[1]) <= step:
            self.pos, self.still = (self.stop_at[0], self.stop_at[1]), self.stop_at[2]
            return
        self.pos = nxt
        if d <= step:
            if self.once:
                self.phases = ()
            self.meta = self.a if self.meta == self.b else self.b


@dataclass
class Scenario:
    name: str
    objects: list                   # column centres (x, y), radius `radius`
    path: list                    # phase 1 waypoints of the person, the last one is beside the corner
    corner: tuple = (8.0, 0.0)
    radius: float = 0.18             # 25 x 25 cm box ~ circumscribed circle
    new_on_return: list = field(default_factory=list)   # appear when GUIDE starts
    walkers: list = field(default_factory=list)        # people walking across (Walker)


class DiagonalWorld(World):
    def __init__(self, sc: Scenario):
        super().__init__(objects=sc.objects, corner=None, person=(0.9, 0.0))
        self.sc, self.path = sc, list(sc.path)
        self.follow = self.follows_behind = self.behind = True
        self.corner_seen = False
        self.person_hist = []
        self.return_started = False
        self.i_return = None            # hist index where the new boxes appear
        self.fixed = list(sc.objects)  # boxes; people walking are added to the scan on every step
        self.crossers = [dataclasses.replace(t) for t in sc.walkers]
        self.crossers_hist = []            # positions of the people walking, per step
        self.hidden = 0                 # steps with the followed person's tag hidden by someone

    def _walk(self):
        if not self.path or self.person is None:
            return
        d_robot = math.hypot(self.person[0] - self.x, self.person[1] - self.y)
        if d_robot > 1.2:                                   # the person waits for the robot
            return
        tx, ty = self.path[0]
        dx, dy = tx - self.person[0], ty - self.person[1]
        d = math.hypot(dx, dy)
        step = PERSON_SPEED * DT
        if d <= step:
            self.person = (tx, ty)
            self.path.pop(0)
        else:
            self.person = (self.person[0] + dx / d * step, self.person[1] + dy / d * step)

    def step(self):
        state = self.n.state.fsm.state
        if state in (State.FOLLOW, State.LOST):
            self._walk()
        if not self.corner_seen and math.hypot(self.sc.corner[0] - self.x,
                                                 self.sc.corner[1] - self.y) < CORNER_DETECTION:
            self.corner_seen = True
        self.corner = self.sc.corner if self.corner_seen else None
        if state == State.GUIDE and not self.return_started:
            self.fixed = self.fixed + list(self.sc.new_on_return)
            self.return_started = True
            self.i_return = len(self.hist)
        phase = "out" if state in (State.FOLLOW, State.LOST, State.APPROACH, State.DYNAMIC_BLOCKED) \
            and not self.return_started else "back"
        for t in self.crossers:
            t.step((self.x, self.y), phase)
        self.objects = self.fixed + [t.pos for t in self.crossers]
        self.crossers_hist.append([t.pos for t in self.crossers])
        # someone between the robot and the person hides the tag from the front camera
        if self.person is not None and any(_between((self.x, self.y), self.person, t.pos) for t in self.crossers):
            self.person_age += DT
            self.hidden += 1
        else:
            self.person_age = 0.05
        e = super().step()
        self.person_hist.append(self.person)
        return e


def _between(a, b, q, width=0.25):
    """q is on the segment a-b (closer than `width` to it, not at the ends)."""
    vx, vy = b[0] - a[0], b[1] - a[1]
    L2 = vx * vx + vy * vy
    if L2 < 1e-6:
        return False
    k = ((q[0] - a[0]) * vx + (q[1] - a[1]) * vy) / L2
    return 0.05 < k < 0.95 and math.hypot(a[0] + k * vx - q[0], a[1] + k * vy - q[1]) < width


def run(sc: Scenario, limit: float = 600.0, plan: bool = True) -> tuple[DiagonalWorld, dict]:
    integ.OBJ_RADIUS = sc.radius
    m = DiagonalWorld(sc)
    m.n.navigation.g = dataclasses.replace(m.n.navigation.g, plan_in_guide=plan)
    error = None
    try:
        m.until(State.DONE, limit)
    except AssertionError as exc:
        error = str(exc)
    finally:
        integ.OBJ_RADIUS = 0.15
    collision = sc.radius + HALF_WIDTH
    def present(i):                                       # new boxes only exist from GUIDE on
        new = m.i_return is None or i < m.i_return
        return [o for o in m.fixed if not (new and o in sc.new_on_return)]
    dist = [min((math.hypot(h[5] - ox, h[6] - oy) for ox, oy in present(i)), default=9.9) - collision
            for i, h in enumerate(m.hist)]
    sep = [math.hypot(h[5] - p[0], h[6] - p[1]) for h, p in zip(m.hist, m.person_hist) if p]
    phase = {}
    for h in m.hist:
        phase[h[0].name] = phase.get(h[0].name, 0) + DT
    r = {
        "finished": error is None,
        "error": error,
        "final_state": m.n.state.fsm.state.name,
        "time_s": round(len(m.hist) * DT, 1),
        "clearance_min_cm": round(100 * min(dist), 1),
        "collisions": sum(1 for d in dist if d < 0),
        "person_dist_max_m": round(max(sep), 2) if sep else None,
        "arrival_error_m": round(math.hypot(m.x, m.y), 2),
        "excuse_me": m.voices.count("excuse_me"),
        "blocked_s": round(sum(DT for h in m.hist if h[0] == State.DYNAMIC_BLOCKED), 1),
        "tag_hidden_s": round(m.hidden * DT, 1),
        "override_s": round(sum(DT for h in m.hist if h[3] == "OVERRIDE"), 1),
        "seconds_per_state": {k: round(v, 1) for k, v in phase.items()},
        "voices": m.voices,
    }
    if m.crossers:                                             # people walking: robot footprint vs person
        dp = [min(math.hypot(h[5] - px, h[6] - py) for px, py in tp) - (sc.radius + HALF_WIDTH)
              for h, tp in zip(m.hist, m.crossers_hist)]
        r["people_clearance_min_cm"] = round(100 * min(dp), 1)
        r["people_collisions"] = sum(1 for d in dp if d < 0)
    # only the return (GUIDE)
    route = m.n.navigation.route
    g = [(i, h) for i, h in enumerate(m.hist) if h[0] == State.GUIDE]
    if g:
        r["return_s"] = round(len(g) * DT, 1)
        r["return_turning_in_place_s"] = round(sum(DT for _, h in g if abs(h[2]) > 0.3 and h[1] < 0.02), 1)
        r["return_deviation_max_m"] = round(max(min(math.hypot(h[5] - a, h[6] - b) for a, b in route) for _, h in g), 2)
        r["return_clearance_min_cm"] = round(100 * min(dist[i] for i, _ in g), 1)
    return m, r


SCENARIOS = [
    Scenario("slalom_3", objects=[(2.0, 0.25), (3.8, -0.25), (5.6, 0.25)],
              path=[(2.0, -0.55), (3.8, 0.55), (5.6, -0.55), (7.0, 0.0), (7.4, 0.8)]),
    Scenario("corridor_80cm", objects=[(3.0, 0.58), (3.0, -0.58), (5.0, 0.0)],
              path=[(3.0, 0.0), (4.2, 0.0), (5.0, 0.7), (6.0, 0.4), (7.0, 0.0), (7.4, 0.8)]),
    Scenario("wall_3_boxes", objects=[(3.5, -0.25), (3.5, 0.0), (3.5, 0.25)],
              path=[(3.0, 0.0), (3.5, 0.85), (4.2, 0.4), (7.0, 0.0), (7.4, 0.8)]),
    Scenario("nine_stacks", objects=[(1.8, 0.5), (2.4, -0.4), (3.3, 0.2), (4.0, -0.6), (4.6, 0.6),
                                      (5.3, -0.1), (6.0, 0.7), (6.3, -0.6), (1.5, -1.0)],
              path=[(1.9, -0.05), (2.9, -0.2), (3.7, -0.15), (4.3, 0.0), (5.0, 0.35), (5.8, 0.25),
                      (7.0, 0.0), (7.4, 0.8)]),
    Scenario("return_wall_with_narrow_gap", objects=[],
              path=[(2.0, 0.0), (5.0, 0.0), (7.0, 0.0), (7.4, 0.8)],
              new_on_return=[(4.0, -0.35), (4.0, 0.0), (4.0, 0.35), (4.0, 1.26)]),
    Scenario("slalom_and_new_box_on_return", objects=[(2.0, 0.25), (3.8, -0.25), (5.6, 0.25)],
              path=[(2.0, -0.55), (3.8, 0.55), (5.6, -0.55), (7.0, 0.0), (7.4, 0.8)],
              new_on_return=[(4.7, 0.05)]),
]

_SLALOM = dict(objects=[(2.0, 0.25), (3.8, -0.25), (5.6, 0.25)],
               path=[(2.0, -0.55), (3.8, 0.55), (5.6, -0.55), (7.0, 0.0), (7.4, 0.8)])

# Phase 1 + 2 with people walking across the diagonal (the exam has 2 or 3).
PEOPLE_SCENARIOS = [
    Scenario("person_crosses_in_front_on_the_way_out", **_SLALOM,
              walkers=[Walker((2.9, -1.2), (2.9, 2.5), phases=("out",), trigger=1.3)]),
    Scenario("person_crosses_in_front_on_the_way_back", **_SLALOM,
              walkers=[Walker((4.7, 1.0), (4.7, -2.5), phases=("back",), trigger=1.0)]),
    Scenario("person_walks_past_at_the_side", **_SLALOM,
              walkers=[Walker((2.9, -2.5), (2.9, 2.5), phases=("out",))]),
    Scenario("person_stops_in_front_12s", **_SLALOM,
              walkers=[Walker((2.9, -2.5), (2.9, 2.5), phases=("out",), stop_at=(2.9, -0.2, 12.0))]),
    Scenario("three_people_out_and_back", **_SLALOM,
              walkers=[Walker((2.9, -2.5), (2.9, 2.5), speed=0.7),
                           Walker((4.7, 2.5), (4.7, -2.5), speed=0.9, offset=0.5),
                           Walker((6.5, -2.5), (6.5, 2.5), speed=0.8, offset=0.3)]),
]


def draw(m: DiagonalWorld, r: dict, route: str) -> None:
    import cv2
    import numpy as np
    sc, k, ox, oy = m.sc, 90, 60, 250
    img = np.full((500, 900, 3), 255, np.uint8)
    px = lambda x, y: (int(ox + k * x), int(oy - k * y))
    for x in range(0, 9):
        cv2.line(img, px(x, -2.5), px(x, 2.5), (235, 235, 235), 1)
    for cx, cy in m.objects:
        nuevo = (cx, cy) in sc.new_on_return
        cv2.circle(img, px(cx, cy), int(k * sc.radius), (0, 0, 200) if nuevo else (80, 80, 80), -1)
    for h, p in zip(m.hist, m.person_hist):
        guide = h[0] in (State.GUIDE, State.WAIT_PERSON, State.DONE, State.TURN_AROUND)
        cv2.circle(img, px(h[5], h[6]), 1, (200, 120, 0) if guide else (0, 140, 0), -1)
        if p and not guide:
            cv2.circle(img, px(*p), 1, (180, 180, 255), -1)
    for tp in m.crossers_hist[::10]:
        for p in tp:
            cv2.circle(img, px(*p), 1, (0, 140, 255), -1)
    cv2.drawMarker(img, px(*sc.corner), (0, 0, 0), cv2.MARKER_TILTED_CROSS, 14, 2)
    cv2.drawMarker(img, px(0, 0), (0, 0, 0), cv2.MARKER_SQUARE, 12, 2)
    txt = (f"{sc.name}  {'DONE' if r['finished'] else 'DID NOT FINISH: ' + r['final_state']}  "
           f"{r['time_s']} s  clearance {r['clearance_min_cm']} cm  person max {r['person_dist_max_m']} m")
    cv2.putText(img, txt, (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
    cv2.putText(img, "green: way out   blue: way back   pink: followed person   orange: people crossing   red: new box",
                (10, 485), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (90, 90, 90), 1)
    cv2.imwrite(route, img)


if __name__ == "__main__":
    import os
    import sys
    out = sys.argv[1] if len(sys.argv) > 1 else None
    plan = "--no-plan" not in sys.argv
    chosen = PEOPLE_SCENARIOS if "--people" in sys.argv else SCENARIOS
    out = out if out and not out.startswith("--") else None
    for sc in chosen:
        m, r = run(sc, plan=plan)
        voices = r.pop("voices")
        print(f"\n== {sc.name}")
        for kk, v in r.items():
            print(f"   {kk}: {v}")
        print(f"   voices: {voices}")
        if out:
            os.makedirs(out, exist_ok=True)
            draw(m, r, os.path.join(out, f"{sc.name}.png"))
