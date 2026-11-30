import pytest

from navigation.interlock import decide


def command(**changes):
    values = dict(now=10., mode="follow", v=.19, omega=.8, intent_stamp=10., scan_stamp=10.,
                  depth_stamp=10., odom_stamp=10., clearance=1., person_status="valid",
                  person_stamp=10., stopped=False, limit_v=.05, limit_w=.35)
    return decide(**(values | changes))


@pytest.mark.parametrize("failure,reason", [
    (dict(stopped=True, clearance=.1), "parada"),
    (dict(intent_stamp=9.75), "intent_timeout"), (dict(scan_stamp=0), "scan_invalid"),
    (dict(depth_stamp=9.6), "depth_invalid"), (dict(odom_stamp=10.01), "odom_invalid"),
    (dict(clearance=.2), "obstacle"), (dict(person_status="lost"), "person_lost"),
    (dict(mode="guide", person_stamp=9.75), "person_stale"), (dict(v=float("nan")), "invalid_value")])
def test_positive_intent_stopped_on_both_axes(failure, reason):
    assert command(**failure) == (0., 0., reason)


def test_limited_navigation_without_person():
    assert command(mode="navigation", person_stamp=0, person_status="lost") == (.05, .35, "clear")
