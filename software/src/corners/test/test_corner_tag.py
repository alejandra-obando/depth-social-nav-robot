import numpy as np

from corners.corner_tag import CornerTag, wall_offsets
from perception.apriltag_detector import TagObservation


def tag(tag_id, x, y):
    return TagObservation(tag_id, "front", x, y, 0.4, 80.0)


def test_wall_offsets_far_corner():
    # Far corner straight ahead (+x). Looking into it, the left wall runs back towards -x, +y.
    off = wall_offsets(3, 7, (1.0, 0.0), 0.30)
    k = 0.30 / np.sqrt(2)
    assert np.allclose(off[3], [k, -k])           # left tag at corner + (-k, +k): corner = tag + (k, -k)
    assert np.allclose(off[7], [k, k])


def test_wall_offsets_start_corner_and_missing_id():
    off = wall_offsets(2, -1, (-1.0, 0.0), 0.30)
    k = 0.30 / np.sqrt(2)
    assert list(off) == [2]
    # Looking along -x the left is -y: the left tag is at corner + (k, -k), so corner = tag + (-k, k).
    assert np.allclose(off[2], [-k, k])


def test_corner_from_either_wall_tag():
    corner = np.array([5.0, 0.0])
    ct = CornerTag(wall_offsets(3, 7, (1.0, 0.0), 0.30), n_confirm=3)
    pose = (2.0, 0.0, 0.0)
    k = 0.30 / np.sqrt(2)
    left_tag = corner + [-k, k] - pose[:2]       # where each tag is, seen from the robot
    right_tag = corner + [-k, -k] - pose[:2]
    ct.update(pose, tag(3, *left_tag))
    ct.update(pose, tag(7, *right_tag))
    ct.update(pose, tag(3, *left_tag))
    assert ct.confirmed
    assert np.allclose(ct.corner, corner, atol=1e-9)
    assert abs(ct.distance(pose) - 3.0) < 1e-9


def test_corner_with_the_robot_turned():
    ct = CornerTag(wall_offsets(3, 7, (1.0, 0.0), 0.30))
    pose = (1.0, 2.0, np.pi / 2)                  # robot at (1, 2) facing +y
    ct.update(pose, tag(7, 2.0, 0.0))             # tag 2 m straight ahead: at (1, 4)
    k = 0.30 / np.sqrt(2)
    assert np.allclose(ct.corner, [1.0 + k, 4.0 + k])


def test_other_ids_are_ignored():
    ct = CornerTag(wall_offsets(2, 6, (-1.0, 0.0), 0.30))
    ct.update((0, 0, 0), tag(3, 1.0, 0.0))
    assert ct.count == 0 and ct.distance((0, 0, 0)) == np.inf
