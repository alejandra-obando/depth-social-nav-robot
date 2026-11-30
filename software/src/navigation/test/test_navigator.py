"""The person and corner tags in the whole controller (no ROS)."""

import numpy as np

from navigation.navigator import Navigator, Observation
from navigation.state_machine import State
from perception.apriltag_detector import TagObservation

K = 0.30 / np.sqrt(2)          # corner_tag_offset along a wall at 45 degrees


def test_far_corner_tag_then_approach_to_0_7_m_from_the_front_edge():
    nav = Navigator()
    assert nav.p.corner_tag_offset == 0.30
    person = TagObservation(0, "front", 0.9, 0.0, 0.3, 80.0)
    # Corner 1.5 m ahead; its right-wall tag (ID 7) is at corner + (-K, -K).
    corner = TagObservation(7, "front", 1.5 - K, -K, 0.4, 80.0)
    cmds = [nav.step(Observation(dt=0.05, pose=(8.0, 0.0, 0.0), tags=[person, corner])) for _ in range(5)]
    assert cmds[-1].state == "APPROACH" and cmds[-1].v > 0          # drives on towards the corner
    assert any(c.alert == "aside" for c in cmds)
    assert np.allclose(nav.far_tag.corner, [9.5, 0.0], atol=1e-6)
    # Front edge 0.70 m from the corner: the end-of-phase signal.
    x = 8.0 + 1.5 - nav.p.front_edge - 0.70
    cmd = nav.step(Observation(dt=0.05, pose=(x, 0.0, 0.0)))
    assert cmd.state == "SIGNAL" and cmd.alert == "corner" and cmd.v == 0.0


def test_start_corner_tag_corrects_home():
    nav = Navigator()
    nav.fsm.state = State.GUIDE
    # Odometry drifted: the corner is seen 0.3 m to the left of where it should be.
    # Robot at (3, 0) facing -x; corner expected at (-start_to_corner, 0), seen at (-s, -0.3).
    # Left-wall tag (ID 2) seen from the room along -x: corner + (K, -K).
    s = nav.p.start_to_corner
    pose = (3.0, 0.0, np.pi)
    tag_odom = np.array([-s + K, -0.3 - K])
    rel = tag_odom - pose[:2]                     # robot faces -x: robot x = -dx, robot y = -dy
    corner = TagObservation(2, "front", -rel[0], -rel[1], 0.4, 80.0)
    for _ in range(5):
        nav.step(Observation(dt=0.05, pose=pose, tags=[corner]))
    assert np.allclose(nav.home, [0.0, -0.3], atol=0.02)


def test_both_calf_tags_make_one_person_measurement():
    nav = Navigator()
    legs = [TagObservation(0, "front", 1.0, 0.1, 0.3, 80.0), TagObservation(4, "front", 1.0, -0.1, 0.3, 60.0)]
    nav.step(Observation(dt=0.05, pose=(0.0, 0.0, 0.0), tags=legs))
    assert np.allclose(nav.tracker.position(), [1.0, 0.0], atol=1e-6)    # between the legs
    # Only the right calf in view: still the person.
    cmd = nav.step(Observation(dt=0.05, pose=(0.0, 0.0, 0.0), tags=legs[1:]))
    assert cmd.state == "FOLLOW" and nav.tracker.age == 0.0


def test_chest_tags_only_in_phase_two():
    nav = Navigator()
    chest = TagObservation(5, "rear", -1.0, 0.0, 1.1, 80.0)
    nav.step(Observation(dt=0.05, pose=(0.0, 0.0, 0.0), tags=[chest]))
    assert not nav.tracker.initialised                # phase 1 ignores the chest
    nav.fsm.state = State.GUIDE
    nav.step(Observation(dt=0.05, pose=(0.0, 0.0, 0.0), tags=[chest]))
    assert nav.tracker.initialised
