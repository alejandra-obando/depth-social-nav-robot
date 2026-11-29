"""The corner tags in the whole controller (no ROS)."""

import numpy as np

from navigation.navigator import Navigator, Observation
from navigation.state_machine import State
from perception.apriltag_detector import TagObservation


def test_far_corner_tag_then_approach_to_0_7_m_from_the_front_edge():
    nav = Navigator()
    person = TagObservation(0, "front", 0.9, 0.0, 0.3, 80.0)
    corner = TagObservation(3, "front", 1.5 - nav.p.corner_tag_inset, 0.0, 0.3, 80.0)   # corner 1.5 m ahead
    cmds = [nav.step(Observation(dt=0.05, pose=(8.0, 0.0, 0.0), tags=[person, corner])) for _ in range(5)]
    assert cmds[-1].state == "APPROACH" and cmds[-1].v > 0          # drives on towards the corner
    assert any(c.alert == "aside" for c in cmds)
    # Front edge 0.70 m from the corner: the end-of-phase signal.
    x = 8.0 + 1.5 - nav.p.front_edge - 0.70
    cmd = nav.step(Observation(dt=0.05, pose=(x, 0.0, 0.0)))
    assert cmd.state == "SIGNAL" and cmd.alert == "corner" and cmd.v == 0.0


def test_start_corner_tag_corrects_home():
    nav = Navigator()
    nav.fsm.state = State.GUIDE
    # Odometry drifted: the corner is seen 0.3 m to the left of where it should be.
    pose = (3.0, 0.0, np.pi)
    corner = TagObservation(2, "front", 3.0 + nav.p.start_to_corner - nav.p.corner_tag_inset, -0.3, 0.3, 80.0)
    for _ in range(5):
        nav.step(Observation(dt=0.05, pose=pose, tags=[corner]))
    assert np.allclose(nav.home, [0.0, 0.3], atol=0.02)
