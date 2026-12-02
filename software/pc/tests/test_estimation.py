"""Kalman, odometry interpolation and geometry, with synthetic data."""
import numpy as np
import pytest

from estimation import CameraMount, OdomHistory, PersonKalman, polar, to_odom, to_robot

S = 1_000_000_000
MS = 1_000_000


def test_frames_round_trip_and_polar():
    pose = (1.0, 2.0, np.pi / 2)
    p = to_odom(pose, (1.0, 0.0))
    assert p == pytest.approx([1.0, 3.0])
    assert to_robot(pose, p) == pytest.approx([1.0, 0.0])
    d, heading = polar((0, 0, 0), (1.0, 1.0))
    assert (d, heading) == (pytest.approx(np.sqrt(2)), pytest.approx(np.pi / 4))


def test_camera_mount():
    m = CameraMount(x=0.163, y=0.0, yaw=0.0, pitch=0.0)
    assert m.to_base(0.2, 1.0) == pytest.approx([1.163, -0.2])      # camera x + = right
    turned = CameraMount(x=0.0, y=0.0, yaw=np.pi / 2, pitch=0.0)
    assert turned.to_base(0.0, 1.0) == pytest.approx([0.0, 1.0])


def test_interpolates_at_the_frame_instant():
    h = OdomHistory()
    h.add([[S, 0.0, 0.0, 0.0], [S + 100 * MS, 0.1, 0.0, 0.2]])
    assert h.pose_at(S + 25 * MS) == pytest.approx((0.025, 0.0, 0.05))
    assert h.pose_at(S + 100 * MS) == pytest.approx((0.1, 0.0, 0.2))


def test_interpolates_the_yaw_the_short_way():
    h = OdomHistory()
    h.add([[S, 0, 0, np.pi - 0.05], [S + 100 * MS, 0, 0, -np.pi + 0.05]])
    assert abs(h.pose_at(S + 50 * MS)[2]) == pytest.approx(np.pi)


def test_extrapolates_a_little_and_then_nothing():
    h = OdomHistory()
    h.add([[S, 0.0, 0, 0], [S + 100 * MS, 0.02, 0, 0]])
    assert h.pose_at(S + 150 * MS)[0] == pytest.approx(0.03)
    assert h.pose_at(S + 400 * MS) is None
    assert h.pose_at(S - 100 * MS) == (0.0, 0, 0)
    assert h.pose_at(S - 400 * MS) is None
    assert OdomHistory().pose_at(S) is None


def test_repeated_samples_gaps_and_trimming():
    h = OdomHistory(keep_s=1.0)
    m = [[S + i * 50 * MS, i * 0.001, 0, 0] for i in range(21)]
    h.add(m[:15])
    h.add(m[10:])                             # every STATE repeats the last second
    assert len(h) == 21
    h.add([[S + 3 * S, 0.02, 0, 0]])          # 2 s gap
    assert h.pose_at(S + 2 * S) is None


def test_odometry_jump_or_clock_going_back_clears_the_history():
    h = OdomHistory()
    h.add([[10 * S, 3.0, 0, 0]])
    h.add([[10 * S + 50 * MS, 0.0, 0, 0]])
    assert h.resets == 1 and len(h) == 1
    h.add([[2 * S, 0.0, 0, 0]])
    assert h.resets == 2 and h.last() == (0.0, 0.0, 0.0) and h.t_last() == 2 * S


def _walk(k, n, v=(0.3, -0.1), noise=0.02, seed=1):
    rng = np.random.default_rng(seed)
    for i in range(n):
        t = S + i * 40 * MS
        real = np.array([1.0, 0.0]) + np.array(v) * i * 0.04
        assert k.update(t, real + rng.normal(0, noise, 2), 1.0)
    return t, real, np.array(v)


def test_kalman_tracks_position_and_velocity():
    k = PersonKalman()
    t, real, v = _walk(k, 100)
    assert k.position() == pytest.approx(real, abs=0.04)
    assert k.velocity() == pytest.approx(v, abs=0.1)
    assert k.position(t + S // 2) == pytest.approx(real + v * 0.5, abs=0.08)


def test_kalman_does_not_extrapolate_forever():
    k = PersonKalman(horizon_s=1.5)
    t, *_ = _walk(k, 60)
    assert k.position(t + 10 * S) == pytest.approx(k.position(t + int(1.5 * S)))


def test_kalman_gate_and_restart():
    k = PersonKalman()
    t, real, _ = _walk(k, 50)
    assert not k.update(t + 40 * MS, real + [1.5, 1.0], 1.0)
    assert k.position() == pytest.approx(real, abs=0.05)
    assert k.update(t + 5 * S, [4.0, 4.0], 1.0)               # after 3 s it starts again
    assert k.position() == pytest.approx([4.0, 4.0]) and k.velocity() == pytest.approx([0, 0])
