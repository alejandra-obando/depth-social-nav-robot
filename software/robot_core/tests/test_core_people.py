"""People walking across the room (the exam has 2 or 3): full phase 1 + 2 (obstacle_scenarios.py)
and the case that broke it: someone standing still who starts walking in front of the robot."""
import pytest

from robot_core.core.state import State, Person
from robot_core.core.events import EventType
from robot_core.tests.obstacle_scenarios import PEOPLE_SCENARIOS, run
from robot_core.tests.test_core_social_navigation import DT, Bench


@pytest.mark.parametrize("sc", PEOPLE_SCENARIOS, ids=[e.name for e in PEOPLE_SCENARIOS])
def test_full_diagonal_with_people_crossing(sc):
    m, r = run(sc)
    assert r["finished"], r["error"]
    assert r["collisions"] == 0 and r["people_collisions"] == 0
    assert r["person_dist_max_m"] <= 1.5                       # exam rule
    assert r["arrival_error_m"] < 0.3
    assert r["voices"][-1] == "arrived" and r["voices"].count("follow_me") == 1
    if "crosses_in_front" in sc.name:                           # crosses in its path: stops and asks
        assert r["excuse_me"] >= 1 and r["blocked_s"] > 0


def _starts_walking_in_front(without_blob_tracking=False):
    """Robot still at the origin facing +x, following a person 3 m ahead. Someone stands 1 m to its
    right for 3 s (its cells become STATIC) and then walks across, 0.55 m in front of the robot."""
    b = Bench(State.FOLLOW, person=Person(3.0, 0.0, 0.0, 0.0, 0.05, "person_back", False))
    if without_blob_tracking:
        b.nav._moving_blobs = lambda new, t: []
    b.objects = [(0.55, -1.0, 0.15)]
    b.run(3.0)
    for k in range(60):                                         # 0.8 m/s towards +y, 3 s
        b.objects = [(0.55, -1.0 + 0.8 * DT * (k + 1), 0.15)]
        b.step()
    return b


def test_someone_standing_still_who_starts_walking_in_front_blocks_and_says_excuse_me():
    assert EventType.DYNAMIC_OBSTACLE in _starts_walking_in_front().types()


def test_without_blob_tracking_it_took_them_for_a_box():
    """The case of the 1 Dec simulation: without tracking, the walker inherits STATIC cell by cell."""
    assert EventType.DYNAMIC_OBSTACLE not in _starts_walking_in_front(without_blob_tracking=True).types()


def _hidden(predicted):
    """Person 1.8 m ahead; someone stands still 1.1 m ahead, out of the 0.6 m stop corridor."""
    b = Bench(State.FOLLOW, person=Person(1.8, 0.0, 0.0, 0.0, 0.05, "person_back", False))
    b.objects = [(1.1, 0.0, 0.15)]
    b.run(2.0)                                               # it is there before: STATIC, no stop
    b.person = Person(1.8, 0.0, 0.0, 0.0, 0.6, "person_back", predicted)
    b.run(0.3)
    return b


def test_if_the_pc_stops_seeing_the_tag_and_someone_is_in_between_it_waits_and_says_excuse_me():
    b = _hidden(predicted=True)
    assert any(e.type == EventType.DYNAMIC_OBSTACLE and e.data.get("reason") == "hides_the_person"
               for _, e in b.events)


def test_if_the_pc_still_sees_them_what_is_in_between_does_not_block():
    assert EventType.DYNAMIC_OBSTACLE not in _hidden(predicted=False).types()
