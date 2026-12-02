"""FSM transitions (docs/architecture_v2.md §6 and §8)."""
import pytest

from robot_core.core.state import AUTHORITY, State
from robot_core.core.events import Event, EventType
from robot_core.core.fsm import CAMERA, FSM, STUBS

DT = 0.05


def ev(*types):
    return [Event(t) for t in types]


def run(f, seconds, events=()):
    """Advance at 20 Hz; returns [(t, voice)]."""
    out = []
    for i in range(round(seconds / DT)):
        out += [(round((i + 1) * DT, 2), v) for v in f.step(DT, events)]
    return out


def test_starts_in_follow_and_says_ready_only_once():
    f = FSM()
    assert f.state == State.FOLLOW
    assert f.step(DT, ev(EventType.PERSON_SEEN)) == ["ready_follow"]
    assert f.step(DT, ev(EventType.PERSON_SEEN)) == []
    assert f.state == State.FOLLOW


def test_follow_lost_follow():
    f = FSM()
    f.step(DT, ev(EventType.PERSON_LOST))
    assert (f.state, f.previous, f.t_in_state) == (State.LOST, State.FOLLOW, 0.0)
    assert f.step(DT, ev(EventType.PERSON_SEEN)) == ["found"]
    assert (f.state, f.previous) == (State.FOLLOW, State.LOST)


def test_lost_speaks_after_1_5_s_and_repeats_every_5():
    f = FSM(State.LOST)
    assert run(f, 12.0) == [(1.5, "lost"), (6.5, "lost"), (11.5, "lost")]
    assert f.state == State.LOST


def test_short_occlusion_does_not_say_lost():
    f = FSM()
    f.step(DT, ev(EventType.PERSON_LOST))
    assert run(f, 1.0) == []
    assert f.step(DT, ev(EventType.PERSON_SEEN)) == ["found"]


def test_reentering_lost_restarts_the_timers():
    f = FSM(State.LOST)
    run(f, 3.0)
    f.step(DT, ev(EventType.PERSON_SEEN))
    f.step(DT, ev(EventType.PERSON_LOST))
    assert run(f, 2.0) == [(1.5, "lost")]


def test_too_far_speaks_with_a_pause_and_keeps_the_state():
    f = FSM()
    voices = run(f, 11.0, ev(EventType.PERSON_FAR))
    assert [v for _, v in voices] == ["too_far"] * 3 and f.state == State.FOLLOW
    assert voices[1][0] - voices[0][0] == pytest.approx(5.0, abs=0.06)


def test_too_far_is_ignored_in_lost():
    f = FSM(State.LOST)
    assert f.step(DT, ev(EventType.PERSON_FAR)) == []


def test_signal_enters_with_voice_and_leaves_after_3_s():
    f = FSM(State.APPROACH)
    assert f.step(DT, ev(EventType.CORNER_REACHED)) == ["corner"]
    assert f.state == State.SIGNAL
    run(f, 2.9)
    assert f.state == State.SIGNAL
    run(f, 0.1)
    assert f.state == State.TURN_AROUND


def test_signal_ignores_tracking_events():
    f = FSM(State.SIGNAL)
    f.step(DT, ev(EventType.PERSON_LOST, EventType.PERSON_SEEN))
    assert f.state == State.SIGNAL


def test_navigation_beats_tracking_in_the_same_tick():
    f = FSM()
    f.step(DT, [Event(EventType.PERSON_LOST), Event(EventType.CORNER_LIDAR)])
    assert f.state == State.APPROACH


@pytest.mark.parametrize("initial", [State.FOLLOW, State.LOST])
@pytest.mark.parametrize("role", ["start_corner", "far_corner"])
def test_any_reported_corner_leads_to_approach(initial, role):
    f = FSM(initial)
    assert f.step(DT, [Event(EventType.CORNER_SEEN, {"role": role})]) == ["step_aside"]
    assert f.state == State.APPROACH


def test_full_manoeuvre_states_and_voices():
    f = FSM(State.APPROACH)
    assert [v for _, v in run(f, 33.0)] == ["step_aside", "step_aside"]         # at 22 and 32 s
    assert f.step(DT, ev(EventType.CORNER_REACHED)) == ["corner"]
    run(f, 3.0)
    assert f.state == State.TURN_AROUND
    assert f.step(DT, ev(EventType.PERSON_BEHIND)) == [] and f.state == State.TURN_AROUND
    assert f.step(DT, ev(EventType.TURN_COMPLETE)) == ["get_behind"] and f.state == State.WAIT_PERSON
    assert [v for _, v in run(f, 12.0)] == ["get_behind"] * 2
    assert f.step(DT, ev(EventType.PERSON_BEHIND)) == ["follow_me"] and f.state == State.GUIDE
    assert run(f, 20.0, ev(EventType.PERSON_BEHIND, EventType.CORNER_SEEN, EventType.PERSON_LOST)) == []


def test_guide_reaches_the_start_says_arrived_and_nothing_changes_in_done():
    f = FSM(State.GUIDE)
    assert f.step(DT, ev(EventType.START_REACHED)) == ["arrived"] and f.state == State.DONE
    assert run(f, 20.0, ev(EventType.PERSON_BEHIND, EventType.PERSON_LOST, EventType.START_REACHED)) == []
    assert f.state == State.DONE


def test_block_in_guide_returns_without_repeating_follow_me():
    f = FSM(State.GUIDE)
    assert f.step(DT, ev(EventType.DYNAMIC_OBSTACLE)) == ["excuse_me"]
    assert f.step(DT, [Event(EventType.OBSTACLE_CLEAR, {"reason": "clear"})]) == [] and f.state == State.GUIDE


def test_only_one_transition_per_tick():
    f = FSM()
    f.step(DT, ev(EventType.PERSON_LOST, EventType.PERSON_SEEN))
    assert f.state == State.LOST


@pytest.mark.parametrize("initial", [State.FOLLOW, State.LOST, State.SIGNAL])
def test_link_down_freezes_and_resumes_when_back(initial):
    f = FSM(initial)
    run(f, 1.0)
    assert f.step(DT, ev(EventType.LINK_DOWN)) == ["no_link"]
    t = f.t_in_state
    assert run(f, 20.0) == []
    assert f.step(DT, ev(EventType.PERSON_LOST, EventType.PERSON_SEEN, EventType.CORNER_REACHED)) == []
    assert (f.state, f.t_in_state, f.frozen) == (initial, t, True)
    f.step(DT, ev(EventType.LINK_OK))
    assert not f.frozen and f.state == initial and f.t_in_state == pytest.approx(t + DT)


def test_frozen_in_lost_resumes_the_timer():
    f = FSM(State.LOST)
    run(f, 1.0)
    f.step(DT, ev(EventType.LINK_DOWN))
    run(f, 10.0)
    f.step(DT, ev(EventType.LINK_OK))                      # t = 1.05
    assert run(f, 1.0) == [(0.45, "lost")]


def test_repeated_link_down_speaks_once_and_ok_together_with_events():
    f = FSM()
    f.step(DT, ev(EventType.LINK_DOWN))
    assert f.step(DT, ev(EventType.LINK_DOWN)) == []
    f.step(DT, ev(EventType.PERSON_LOST, EventType.LINK_OK))     # the link is processed first
    assert f.state == State.LOST


def test_complete_tables_and_declared_stubs():
    assert set(AUTHORITY) == set(CAMERA) == set(State)
    assert set(State) - STUBS == {State.FOLLOW, State.LOST, State.APPROACH, State.SIGNAL,
                                   State.TURN_AROUND, State.WAIT_PERSON, State.DYNAMIC_BLOCKED,
                                   State.GUIDE, State.DONE}
    assert CAMERA[State.FOLLOW] == CAMERA[State.LOST] == (1, 25, 25)
    assert CAMERA[State.GUIDE] == (3, 3, 25)


# --- DYNAMIC_BLOCKED ---------------------------------------------------------------------------
@pytest.mark.parametrize("source", [State.FOLLOW, State.APPROACH, State.GUIDE])
def test_dynamic_obstacle_blocks_and_clear_returns_to_previous_without_voice(source):
    f = FSM(source)
    assert f.step(DT, ev(EventType.DYNAMIC_OBSTACLE)) == ["excuse_me"]
    assert f.state == State.DYNAMIC_BLOCKED and f.previous == source
    assert f.step(DT, [Event(EventType.OBSTACLE_CLEAR, {"reason": "clear"})]) == []
    assert f.state == source


def test_blocked_in_guide_ignores_person_not_behind_and_returns_to_guide():
    f = FSM(State.GUIDE)
    f.step(DT, ev(EventType.DYNAMIC_OBSTACLE))
    f.step(DT, ev(EventType.PERSON_NOT_BEHIND))
    assert f.state == State.DYNAMIC_BLOCKED
    f.step(DT, [Event(EventType.OBSTACLE_CLEAR, {"reason": "clear"})])
    assert f.state == State.GUIDE                      # the PC sends it again if it still does not see them
    assert f.step(DT, ev(EventType.PERSON_NOT_BEHIND)) == ["get_behind"] and f.state == State.WAIT_PERSON


def test_blocked_ignores_tracking_events():
    f = FSM()
    f.step(DT, ev(EventType.DYNAMIC_OBSTACLE))
    f.step(DT, ev(EventType.PERSON_LOST, EventType.CORNER_SEEN))
    assert f.state == State.DYNAMIC_BLOCKED


def test_excuse_me_is_repeated_only_once_after_4_s():
    f = FSM()
    f.step(DT, ev(EventType.DYNAMIC_OBSTACLE))
    assert run(f, 6.0) == [(4.0, "excuse_me")]      # the entry already said "excuse_me" once


def test_blocked_returns_by_itself_after_10_s():
    f = FSM(State.APPROACH)
    f.step(DT, ev(EventType.DYNAMIC_OBSTACLE))
    run(f, 9.8)
    assert f.state == State.DYNAMIC_BLOCKED
    run(f, 0.4)
    assert f.state == State.APPROACH


def test_dynamic_blocked_has_navigation_authority_and_d415_camera():
    from robot_core.core.state import Authority
    assert AUTHORITY[State.DYNAMIC_BLOCKED] == Authority.NAVIGATION
    assert CAMERA[State.DYNAMIC_BLOCKED] == CAMERA[State.FOLLOW]


def test_phase_2_waits_for_the_person_and_ends_at_the_start():
    f = FSM(State.GUIDE)
    assert f.step(DT, ev(EventType.PERSON_NOT_BEHIND)) == ["get_behind"] and f.state == State.WAIT_PERSON
    assert f.step(DT, ev(EventType.PERSON_BEHIND)) == ["follow_me"] and f.state == State.GUIDE
    assert f.step(DT, ev(EventType.START_REACHED)) == ["arrived"] and f.state == State.DONE
    assert f.step(DT, ev(EventType.PERSON_NOT_BEHIND)) == [] and f.state == State.DONE

