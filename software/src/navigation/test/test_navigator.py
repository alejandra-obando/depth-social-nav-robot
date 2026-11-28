"""The corner tags in the whole controller (no ROS)."""

import numpy as np

from navigation.navigator import Navigator, Observation
from navigation.state_machine import State
from perception.apriltag_detector import TagObservation


def test_far_corner_tag_ends_phase_one():
    nav = Navigator()
    pose = (8.0, 0.0, 0.0)
    person = TagObservation(0, "front", 0.9, 0.0, 0.3, 80.0)
    corner = TagObservation(3, "front", 1.5, 0.0, 0.3, 80.0)
    states = [nav.step(Observation(dt=0.05, pose=pose, tags=[person, corner])).state for _ in range(5)]
    assert "SIGNAL" in states


def test_start_corner_tag_corrects_home():
    nav = Navigator()
    nav.fsm.state = State.GUIDE
    # Odometry drifted: the corner is seen 0.3 m to the left of where it should be.
    pose = (3.0, 0.0, np.pi)
    corner = TagObservation(2, "front", 3.0 + nav.p.start_to_corner - nav.p.corner_tag_inset, -0.3, 0.3, 80.0)
    for _ in range(5):
        nav.step(Observation(dt=0.05, pose=pose, tags=[corner]))
    assert np.allclose(nav.home, [0.0, 0.3], atol=0.02)
