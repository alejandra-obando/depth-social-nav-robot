"""Full diagonal (phase 1 + phase 2) with several static obstacles (obstacle_scenarios.py)."""
import pytest

from robot_core.core.state import State
from robot_core.tests import test_core_integration as integ
from robot_core.tests.obstacle_scenarios import SCENARIOS, Scenario, DiagonalWorld, run


@pytest.mark.parametrize("sc", SCENARIOS, ids=[e.name for e in SCENARIOS])
def test_diagonal_completa_con_varios_obstaculos_fijos(sc):
    m, r = run(sc)
    assert r["finished"], r["error"]
    assert r["collisions"] == 0 and r["clearance_min_cm"] > 0
    assert r["person_dist_max_m"] <= 1.5                       # exam rule
    assert r["arrival_error_m"] < 0.3
    assert r["excuse_me"] == 0                                    # fixed boxes are not "dynamic"
    assert r["voices"][-1] == "arrived" and r["voices"].count("follow_me") == 1
    assert r["return_turning_in_place_s"] <= 1.0                  # the return does not turn in place
    assert r["return_clearance_min_cm"] > 5.0


def test_objeto_que_aparece_junto_a_las_cajas_si_bloquea():
    """The static-cell memory must not hide a real new object in front of the robot."""
    sc = Scenario("dynamic_between_boxes", objects=[(2.0, 0.25), (3.8, -0.25), (5.6, 0.25)],
                    path=[(2.0, -0.55), (3.8, 0.55), (5.6, -0.55), (7.0, 0.0), (7.4, 0.8)])
    integ.OBJ_RADIUS = sc.radius
    try:
        m = DiagonalWorld(sc)
        while m.x < 3.0:
            m.step()
        m.fixed = m.fixed + [(m.x + 0.55, m.y)]                 # someone steps in front of the robot (step() rebuilds objects from fixed)
        blocked = False
        for _ in range(40):
            if m.step().fsm.state == State.DYNAMIC_BLOCKED:
                blocked = True
                break
        assert blocked and "excuse_me" in m.voices
    finally:
        integ.OBJ_RADIUS = 0.15
