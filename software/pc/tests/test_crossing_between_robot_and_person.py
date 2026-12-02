"""Someone crosses BETWEEN the robot and the person it follows (phase 1), with the PC's real tracker.

The kinematic world of robot_core/tests/obstacle_scenarios.py, but what the PC sends comes from
`tracking.Follower` (the code that runs in follow.py): the person's back tag is "seen" by the D415
when it is inside its field of view and nobody stands in the line of sight. So the loss after
t_lost (0.4 s), the LOST search and the recovery are the real ones.

    cd software && pc/.venv/bin/python -m pytest pc/tests/test_crossing_between_robot_and_person.py -s
"""
import math

import pytest

from estimation import to_robot
from robot_core.core.events import Event, EventType
from robot_core.core.state import Person, State
from robot_core.tests import obstacle_scenarios as sc
from tracking import Follower, load_config

FOV = math.radians(69.4) / 2        # D415 colour, horizontal half angle
RANGE = 4.0                         # [m] the 7.5 cm tag is detected up to about here
FROM_PC = {"PERSON_SEEN", "PERSON_LOST", "PERSON_FAR", "PERSON_NEAR"}


class WorldWithPC(sc.DiagonalWorld):
    """Phase 1 (until the far corner): the PC is the real Follower. Phase 2 keeps the simple model."""

    def __init__(self, scenario):
        super().__init__(scenario)
        self.follower = Follower(load_config())
        self.seen_hist = []

    def _pc(self, state):
        if self.return_started or state not in (State.FOLLOW, State.LOST, State.DYNAMIC_BLOCKED):
            return super()._pc(state)
        pose = (self.x, self.y, self.yaw)
        measurement = None
        rel = to_robot(pose, self.person)
        visible = (self.person_age <= 0.05 + 1e-9 and 0.3 < math.hypot(*rel) < RANGE
                   and abs(math.atan2(rel[1], rel[0])) < FOV)
        if visible:
            measurement = {0: self.follower.config.camera.to_camera(rel)}
        self.seen_hist.append(visible)
        f = self.n.state.fsm
        st = {"odom": [[self.t, self.x, self.y, self.yaw]],
              "fsm": {"state": f.state.name, "t_in_state": f.t_in_state, "frozen": f.frozen}}
        s = self.follower.process(self.t, measurement, st, 0.0, True)
        person = Person(**s.person) if s.person else None
        return s.vx, s.w, person, [Event(EventType[e]) for e in s.events if e in FROM_PC]


def run_with_pc(scenario, limit=400.0):
    sc.integ.OBJ_RADIUS = scenario.radius
    m = WorldWithPC(scenario)
    try:
        m.until(State.DONE, limit)
        finished = True
    except AssertionError:
        finished = False
    finally:
        sc.integ.OBJ_RADIUS = 0.15
    states = [h[0] for h in m.hist]
    lost = sum(sc.DT for e in states if e == State.LOST)
    turning_searching = sum(sc.DT for h in m.hist if h[0] == State.LOST and abs(h[2]) > 0.2)
    sep = [math.hypot(h[5] - p[0], h[6] - p[1]) for h, p in zip(m.hist, m.person_hist) if p]
    dp = [min(math.hypot(h[5] - px, h[6] - py) for px, py in tp) - (scenario.radius + sc.HALF_WIDTH)
          for h, tp in zip(m.hist, m.crossers_hist)]
    return m, {"finished": finished, "final_state": m.n.state.fsm.state.name,
               "time_s": round(len(m.hist) * sc.DT, 1), "lost_s": round(lost, 1),
               "turning_searching_s": round(turning_searching, 1),
               "blocked_s": round(sum(sc.DT for e in states if e == State.DYNAMIC_BLOCKED), 1),
               "tag_hidden_s": round(m.hidden * sc.DT, 1), "person_dist_max_m": round(max(sep), 2),
               "crosser_clearance_cm": round(100 * min(dp), 1), "voices": m.voices}


# Crosses once, from the robot's right to its left, 0.8 m/s. The followed person walks ~0.9-1.2 m ahead.
_NO_BOXES = dict(objects=[], path=[(2.0, 0.0), (5.0, 0.0), (7.0, 0.0), (7.4, 0.8)])
CROSSINGS = [
    # crosses right in front of the robot (inside its stop zone, ~0.55 m from its centre)
    sc.Scenario("crosses_close_to_the_robot", **_NO_BOXES,
                walkers=[sc.Walker((2.6, -1.2), (2.6, 1.6), phases=("out",), trigger=0.85, once=True)]),
    # crosses just in front of the followed person (out of the stop zone, inside the line of sight)
    sc.Scenario("crosses_right_in_front_of_the_person", **_NO_BOXES,
                walkers=[sc.Walker((2.6, -1.2), (2.6, 1.6), phases=("out",), trigger=1.25, once=True)]),
    sc.Scenario("crosses_slowly_in_front_of_the_person", **_NO_BOXES,
                walkers=[sc.Walker((2.6, -1.2), (2.6, 1.6), speed=0.4, phases=("out",), trigger=1.25,
                                   once=True)]),
    # stops between the two for 6 s (before: "I lost you" twice and 7 s spinning to search)
    sc.Scenario("stays_6s_between_the_two", **_NO_BOXES,
                walkers=[sc.Walker((2.6, -1.2), (2.6, 1.6), phases=("out",), trigger=1.25, once=True,
                                   stop_at=(2.6, 0.0, 6.0))]),
]


@pytest.mark.parametrize("scenario", CROSSINGS, ids=[s.name for s in CROSSINGS])
def test_crossing_between_robot_and_person(scenario):
    m, r = run_with_pc(scenario)
    print("\n", scenario.name, {k: v for k, v in r.items() if k != "voices"}, "\n voices:", r["voices"])
    assert r["finished"], r["final_state"]
    assert r["crosser_clearance_cm"] > 0                      # nobody is hit
    assert r["person_dist_max_m"] <= 1.5
    assert r["tag_hidden_s"] > 0                              # the scenario really hides the tag
    # the person was only hidden: the robot waits ("excuse me"), it does not search spinning
    assert "lost" not in r["voices"] and r["turning_searching_s"] == 0 and r["lost_s"] < 0.5
    assert "excuse_me" in r["voices"]
