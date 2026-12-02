"""VFH+ in pure Python (core/vfh.py)."""
import math

from robot_core.core.vfh import VFH


def ring(r, n=72):
    return [(r * math.cos(2 * math.pi * i / n), r * math.sin(2 * math.pi * i / n)) for i in range(n)]


def test_without_obstacles_it_goes_to_the_goal_at_full_speed():
    assert VFH()([], 0.7) == (0.7, 1.0)


def test_far_obstacles_are_ignored():
    assert VFH()([(2.0, 0.0)], 0.0) == (0.0, 1.0)


def test_obstacle_in_front_is_avoided_and_a_free_goal_is_kept():
    v = VFH()
    d, f = v([(0.5, 0.0)], 0.0)
    assert d is not None and abs(d) > 0.3 and f > 0
    assert VFH()([(0.5, 0.0)], 1.5)[0] == 1.5       # the gap on the left already contains the goal


def test_chooses_the_side_of_the_goal():
    assert VFH()([(0.5, 0.0)], 0.2)[0] > 0.3
    assert VFH()([(0.5, 0.0)], -0.2)[0] < -0.3


def test_gap_narrower_than_the_robot_is_not_taken():
    # two posts 0.40 m apart: radius 0.163 + margin 0.10 needs 0.53 m
    d, _ = VFH()([(0.45, 0.2), (0.45, -0.2)], 0.0)
    assert d is None or abs(d) > 0.4
    d, _ = VFH()([(0.45, 0.45), (0.45, -0.45)], 0.0)    # 0.90 m: it fits
    assert d == 0.0


def test_everything_blocked_returns_none():
    assert VFH()(ring(0.4), 0.0) == (None, 0.0)


def test_speed_drops_with_closeness_and_reaches_zero():
    v = VFH()
    assert v([(0.9, 0.0)], 0.0)[1] == 1.0
    d, f = VFH()([(0.7, 0.3)], 0.0)                 # free goal, obstacle at 0.76 m grazing
    assert d == 0.0 and 0.9 < f < 1.0
    assert VFH()([(0.30, 0.0)], 3.0)[1] == 1.0     # the obstacle is not in the chosen direction


def test_hysteresis_a_sector_stays_blocked_between_the_thresholds():
    v = VFH()
    v([(0.5, 0.0)], 0.0)
    k = v._sector(0.0)
    assert v.blocked[k]
    v([(0.62, 0.0)], 0.0)                              # between d_block (0.55) and d_free (0.7)
    assert v.blocked[k]
    v([(0.8, 0.0)], 0.0)
    assert not v.blocked[k]


def test_reset_forgets_the_hysteresis():
    v = VFH()
    v([(0.5, 0.0)], 0.0)
    v.reset()
    assert not any(v.blocked) and v.previous == 0.0
