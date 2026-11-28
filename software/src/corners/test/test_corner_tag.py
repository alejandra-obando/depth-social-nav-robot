import numpy as np

from corners.corner_tag import CornerTag
from perception.apriltag_detector import TagObservation


def tag(tag_id, x, y):
    return TagObservation(tag_id, "front", x, y, 0.3, 80.0)


def test_corner_from_tag_in_odometry_frame():
    ct = CornerTag(3, inset=0.13, n_confirm=3)
    pose = (1.0, 2.0, np.pi / 2)              # robot at (1, 2) facing +y
    for _ in range(3):
        ct.update(pose, tag(3, 2.0, 0.0))     # tag 2 m straight ahead
    assert ct.confirmed
    assert np.allclose(ct.corner, [1.0, 4.13], atol=1e-6)
    assert abs(ct.distance(pose) - 2.13) < 1e-6


def test_other_ids_are_ignored():
    ct = CornerTag(2)
    ct.update((0, 0, 0), tag(3, 1.0, 0.0))
    assert ct.count == 0 and ct.distance((0, 0, 0)) == np.inf
