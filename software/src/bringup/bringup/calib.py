"""Calibration of the wheel odometry: the maths of ``calib_moves``, without ROS.

Each move gives three numbers for the same motion:

* odom   : what ``odometry/filtered`` says (EKF: wheels for the distance, wheels + BNO055 for the yaw);
* raw    : what the wheels alone say (``/odom`` of wallens_driver);
* real   : what the tape (or the LiDAR, see below) says.

From many moves ``summary`` fits one factor real/odom for the distance and one for the
angle, and turns them into new values for wallens_driver.yaml (wallens repository):

* distance  -> wheel_radius     (both the odometry and the speed sent to the wheels scale with it)
* yaw/metre while driving straight -> k_left (trim of the left wheel; the rule comes from the
  notes in wallens_driver.yaml: k_left 0.996 -> +1.8 deg/m, 1.004 -> -1.7 deg/m)
* angle (wheels alone) -> wheel_separation

LiDAR estimates, used when no tape value is typed:

* straight move: change of the range straight ahead (the robot must face a wall < 6 m away);
* turn: the rotation that best overlays the scan after the turn on the scan before it,
  searched only within 25 deg of the odometry (a square room looks the same every 90 deg).
"""

import math
import re

import numpy as np

# k_left change per (deg/m) of heading drift, from the wallens_driver.yaml notes:
# 0.996 -> +2.7 deg in 1.5 m, 1.004 -> -2.6 deg in 1.5 m  =>  dk / d(deg/m) = 0.008 / 3.53.
K_LEFT_PER_DEG_M = 0.00227


def parse_command(text):
    """'50' -> (50, 0) cm/deg; '50 90' -> (50, 90); 'g 90', '90g', '90°', '0 90' -> (0, 90);
    '-20cm' -> (-20, 0).  Returns None for an empty or unreadable line."""
    t = text.strip().lower().replace(",", " ").replace("grados", "g").replace("°", "g").replace("deg", "g")
    if not t:
        return None
    if t.startswith("g "):
        t = "0 " + t[2:]
    dist = ang = None
    for tok in re.findall(r"-?\d+(?:\.\d+)?\s*(?:cm|g)?", t):
        val = float(re.match(r"-?\d+(?:\.\d+)?", tok).group())
        if tok.endswith("g"):
            ang = val
        elif tok.endswith("cm") or dist is None:
            dist = val
        elif ang is None:
            ang = val
    if dist is None and ang is None:
        return None
    return float(dist or 0.0), float(ang or 0.0)


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def delta(pose0, pose1, yaw_turned_deg):
    """Motion between two odometry poses (x, y, yaw), in the frame of the first one:
    forward [cm], left [cm], turned [deg] (``yaw_turned_deg`` is the unwrapped turn)."""
    x0, y0, th0 = pose0
    dx, dy = pose1[0] - x0, pose1[1] - y0
    c, s = math.cos(th0), math.sin(th0)
    return 100.0 * (c * dx + s * dy), 100.0 * (-s * dx + c * dy), yaw_turned_deg


def bin_scan(angles, ranges, n=360):
    """Ranges on a 1-degree grid of robot-frame angles (nearest return per bin, nan if none)."""
    out = np.full(n, np.inf)
    k = np.floor(np.degrees(np.mod(np.asarray(angles, float), 2 * np.pi)) * n / 360.0).astype(int) % n
    np.minimum.at(out, k, np.asarray(ranges, float))
    out[np.isinf(out)] = np.nan
    return out


def lidar_forward(before, after, half_width=3, max_range=6.0):
    """Distance driven forward [cm] from the change of the range straight ahead, or None."""
    idx = [i % len(before) for i in range(-half_width, half_width + 1)]
    b, a = before[idx], after[idx]
    ok = np.isfinite(b) & np.isfinite(a) & (b < max_range)
    if ok.sum() < 3:
        return None
    return float(100.0 * np.median(b[ok] - a[ok]))


def lidar_turn(before, after, guess_deg, window=25):
    """Turn [deg, + = left] that overlays ``after`` on ``before``, searched around ``guess_deg``.

    A wall seen at angle a before the turn is seen at a - turn after it, so
    after[b] ~ before[b + turn].  Returns None if the scans overlap too little.
    """
    n = len(before)
    costs = {}
    for s in range(int(round(guess_deg)) - window, int(round(guess_deg)) + window + 1):
        b = np.roll(before, -s)              # b[k] = before[k + s]
        ok = np.isfinite(b) & np.isfinite(after)
        if ok.sum() < n // 4:
            continue
        costs[s] = float(np.median(np.abs(after[ok] - b[ok])))
    if len(costs) < 3:
        return None
    s = min(costs, key=costs.get)
    if s - 1 in costs and s + 1 in costs:      # parabola through the three best for a sub-degree value
        c0, c1, c2 = costs[s - 1], costs[s], costs[s + 1]
        den = c0 - 2 * c1 + c2
        if den > 1e-9:
            return float(s + 0.5 * (c0 - c2) / den)
    return float(s)


def fit_factor(odom, real):
    """Least-squares factor f with real ~ f * odom (through zero), and the rms error after it."""
    o, r = np.asarray(odom, float), np.asarray(real, float)
    if len(o) == 0 or not np.any(o):
        return None, None
    f = float(np.dot(o, r) / np.dot(o, o))
    return f, float(np.sqrt(np.mean((r - f * o) ** 2)))


def summary(rows, wheel_radius=0.0360, wheel_separation=0.2647, k_left=1.000):
    """Text with the fitted factors and the suggested wallens_driver.yaml values.

    ``rows``: dicts with cmd_cm, cmd_deg, odom_cm, odom_side_cm, odom_deg, raw_cm, raw_deg,
    real_cm, real_deg (real_* may be None).
    """
    lines = []
    straight = [r for r in rows if r["cmd_cm"] != 0 and r["cmd_deg"] == 0]
    turns = [r for r in rows if r["cmd_deg"] != 0 and r["cmd_cm"] == 0]

    d = [r for r in straight if r["real_cm"] is not None]
    if d:
        f, rms = fit_factor([r["odom_cm"] for r in d], [r["real_cm"] for r in d])
        fr, _ = fit_factor([r["raw_cm"] for r in d], [r["real_cm"] for r in d])
        lines.append(f"DISTANCE ({len(d)} moves): real = {f:.4f} x odometry (rms {rms:.1f} cm after the fit)")
        if fr:
            lines.append(f"  -> wheel_radius {wheel_radius:.4f} -> {wheel_radius * fr:.4f}  "
                         f"({'the robot goes FARTHER than it thinks' if fr > 1 else 'the robot goes LESS than it thinks'}"
                         f", {abs(fr - 1) * 100:.1f} %)")
    metres = sum(abs(r["odom_cm"]) for r in straight) / 100.0
    if metres > 0.3:
        drift = sum(r["odom_deg"] * np.sign(r["odom_cm"]) for r in straight) / metres
        side = sum(r["odom_side_cm"] * np.sign(r["odom_cm"]) for r in straight) / metres
        lines.append(f"STRAIGHT LINE ({metres:.1f} m): heading drift {drift:+.1f} deg/m, sideways {side:+.1f} cm/m "
                     "(+ = to the left)")
        if abs(drift) > 0.5:
            lines.append(f"  -> k_left {k_left:.3f} -> {k_left + K_LEFT_PER_DEG_M * drift:.3f}")
        else:
            lines.append("  -> k_left is fine (drift < 0.5 deg/m)")

    a = [r for r in turns if r["real_deg"] is not None]
    if a:
        f, rms = fit_factor([r["odom_deg"] for r in a], [r["real_deg"] for r in a])
        fr, _ = fit_factor([r["raw_deg"] for r in a], [r["real_deg"] for r in a])
        lines.append(f"ANGLE ({len(a)} turns): real = {f:.4f} x odometry/filtered (rms {rms:.1f} deg after the fit)")
        if abs(f - 1) > 0.02:
            lines.append("  -> the EKF yaw (BNO055 gyro + wheels) is off by "
                         f"{abs(f - 1) * 100:.1f} %: check the IMU calibration / mounting before the wheels")
        if fr:
            lines.append(f"  wheels alone: real = {fr:.4f} x /odom  -> wheel_separation {wheel_separation:.4f} -> "
                         f"{wheel_separation / fr:.4f}")
    if not lines:
        lines.append("No move with a measured value yet.")
    return "\n".join(lines)
