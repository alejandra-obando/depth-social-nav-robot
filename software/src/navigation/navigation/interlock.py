"""Final motion decision for the Wallens base. All times are source ROS seconds on the Pi."""
import math


def fresh(now, stamp, limit):
    return 0 < stamp and 0 <= now - stamp < limit


def decide(now, mode, v, omega, intent_stamp, scan_stamp, depth_stamp, odom_stamp,
           clearance, person_status, person_stamp, stopped, limit_v, limit_w):
    reason = "clear"
    if stopped:
        reason = "parada"
    elif not fresh(now, intent_stamp, 0.25):
        reason = "intent_timeout"
    elif not fresh(now, scan_stamp, 0.30):
        reason = "scan_invalid"
    elif not fresh(now, depth_stamp, 0.30):
        reason = "depth_invalid"
    elif not fresh(now, odom_stamp, 0.25):
        reason = "odom_invalid"
    elif mode != "navigation" and not fresh(now, person_stamp, 0.25):
        reason = "person_stale"
    elif mode != "navigation" and person_status != "valid":
        reason = "person_" + person_status
    elif not all(map(math.isfinite, (v, omega, clearance, limit_v, limit_w))):
        reason = "invalid_value"
    elif clearance <= 0.20:  # base stop_distance + hysteresis, from the footprint edge
        reason = "obstacle"
    if reason != "clear":
        return 0.0, 0.0, reason
    return max(0., min(v, limit_v)), max(-limit_w, min(omega, limit_w)), reason
