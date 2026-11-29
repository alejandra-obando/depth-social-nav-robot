import math

import numpy as np

from bringup.calib import (bin_scan, delta, fit_factor, lidar_forward, lidar_turn, parse_command,
                           summary)


def test_parse_command():
    assert parse_command("50") == (50, 0)
    assert parse_command("-20cm") == (-20, 0)
    assert parse_command("g 90") == (0, 90)
    assert parse_command("g -45") == (0, -45)
    assert parse_command("90g") == (0, 90)
    assert parse_command("90°") == (0, 90)
    assert parse_command("50 90") == (50, 90)
    assert parse_command("10 cm, 5 grados") == (10, 5)
    assert parse_command("") is None and parse_command("hola") is None


def test_delta_in_the_frame_of_the_start():
    # robot at (1, 1) facing +y drives to (1, 1.5): 50 cm forward, nothing sideways
    f, side, turned = delta((1.0, 1.0, math.pi / 2), (1.0, 1.5, math.pi / 2), 0.0)
    assert abs(f - 50) < 1e-9 and abs(side) < 1e-9


def room_scan(yaw_deg=0.0, forward=0.0):
    """1-degree scan of a 4 x 6 m room from a robot at (1 + forward, 2), turned yaw_deg left."""
    a = np.radians(np.arange(360) + 0.5)
    world = a + math.radians(yaw_deg)
    x0, y0 = 1.0 + forward, 2.0
    with np.errstate(divide="ignore"):
        tx = np.where(np.cos(world) > 0, (4 - x0) / np.cos(world), -x0 / np.cos(world))
        ty = np.where(np.sin(world) > 0, (6 - y0) / np.sin(world), -y0 / np.sin(world))
    return a, np.minimum(np.abs(tx), np.abs(ty))


def test_lidar_estimates_in_a_box_room():
    b = bin_scan(*room_scan())
    assert abs(lidar_forward(b, bin_scan(*room_scan(forward=0.5))) - 50) < 1.5
    for turn in (37.0, -90.0, 180.0):
        est = lidar_turn(b, bin_scan(*room_scan(yaw_deg=turn)), guess_deg=turn + 6)
        assert abs(est - turn) < 1.0, (turn, est)


def test_fit_and_summary():
    f, rms = fit_factor([100, 50], [103, 51.5])
    assert abs(f - 1.03) < 1e-9 and rms < 1e-9
    rows = [dict(cmd_cm=100, cmd_deg=0, odom_cm=100, odom_side_cm=2, odom_deg=2.0, raw_cm=100, raw_deg=3,
                 real_cm=103, real_deg=None),
            dict(cmd_cm=0, cmd_deg=90, odom_cm=0, odom_side_cm=0, odom_deg=90, raw_cm=0, raw_deg=99,
                 real_cm=None, real_deg=90)]
    text = summary(rows, wheel_radius=0.036, wheel_separation=0.2647, k_left=1.0)
    assert "wheel_radius 0.0360 -> 0.0371" in text
    assert "k_left 1.000 -> 1.005" in text
    assert "wheel_separation 0.2647 -> 0.2912" in text
