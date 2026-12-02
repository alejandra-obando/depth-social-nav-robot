"""Two-layer arbiter (docs/architecture_v2.md §7)."""
import pytest

from robot_core.core.arbiter import V_MAX, W_MAX, Order, arbitrate
from robot_core.core.state import Authority, Mode
from robot_core.core.navigation import NavOutput

T = 10_000_000_000
MS = 1_000_000
PASS = NavOutput()


def arb(authority=Authority.TRACKING, trk=Order(0.1, 0.2, T), nav=PASS, t_nav=T, t_cmd=T, t_odom=T):
    return arbitrate(T, authority, trk, nav, t_nav, t_cmd, t_odom)


def test_pass_lets_the_authority_through():
    d = arb()
    assert (d.vx, d.w, d.source) == (0.1, 0.2, "TRACKING")


def test_tracking_timeout():
    assert (arb(trk=Order(0.1, 0.2, T - 300 * MS)).vx) == 0.1
    d = arb(trk=Order(0.1, 0.2, T - 301 * MS))
    assert (d.vx, d.w) == (0, 0) and d.reason == "tracking is not talking"
    assert arb(trk=None).vx == 0


def test_without_link_it_stops_even_if_navigation_has_the_authority():
    nav = NavOutput(Mode.OVERRIDE, cmd=(0.1, 0.1))
    for t_cmd in (None, T - 301 * MS):
        d = arb(Authority.NAVIGATION, nav=nav, t_cmd=t_cmd)
        assert (d.vx, d.w, d.source) == (0, 0, "link")


def test_without_odometry_it_stops():
    assert arb(t_odom=None).source == "no_odom"
    assert arb(t_odom=T - 501 * MS).source == "no_odom"


def test_silent_navigation_stops_everything():
    for nav, t in ((None, None), (PASS, T - 301 * MS)):
        d = arb(nav=nav, t_nav=t)
        assert (d.vx, d.w, d.source) == (0, 0, "navigation_silent")


@pytest.mark.parametrize("authority", list(Authority))
def test_stop_always_wins(authority):
    d = arb(authority, nav=NavOutput(Mode.STOP, cmd=(0.1, 0.1)))
    assert (d.vx, d.w, d.source) == (0, 0, "STOP")


def test_limit_only_clips_vx():
    d = arb(nav=NavOutput(Mode.LIMIT, v_max=0.05))
    assert (d.vx, d.w, d.mode, d.v_max) == (0.05, 0.2, Mode.LIMIT, 0.05)
    assert arb(nav=NavOutput(Mode.LIMIT, v_max=0.5)).vx == 0.1
    assert arb(nav=NavOutput(Mode.LIMIT)).vx == 0.0          # without v_max: do not move forward
    assert arb(nav=NavOutput(Mode.LIMIT, v_max=-1.0)).vx == 0.0


def test_override_beats_tracking():
    d = arb(nav=NavOutput(Mode.OVERRIDE, cmd=(0.05, -0.5)), trk=None)
    assert (d.vx, d.w, d.source) == (0.05, -0.5, "OVERRIDE")
    assert arb(nav=NavOutput(Mode.OVERRIDE)).vx == 0


def test_navigation_and_fsm_authority():
    d = arb(Authority.NAVIGATION, nav=NavOutput(cmd=(0.07, 0.3)))
    assert (d.vx, d.w, d.source) == (0.07, 0.3, "NAVIGATION")
    assert arb(Authority.NAVIGATION).vx == 0                        # the stub gives no command
    d = arb(Authority.FSM, nav=NavOutput(cmd=(0.07, 0.3)))
    assert (d.vx, d.w) == (0, 0)


def test_saturation_and_non_finite_values():
    d = arb(trk=Order(1.0, -9.0, T))
    assert (d.vx, d.w) == (V_MAX, -W_MAX)
    d = arb(trk=Order(float("nan"), float("inf"), T))
    assert (d.vx, d.w) == (0, 0)
