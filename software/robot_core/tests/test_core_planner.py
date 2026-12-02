"""Map of the diagonal and path back (core/planner.py)."""
import math
import time

from robot_core.core.planner import GlobalMap, PlanParams, plan

ROUTE = [(0.2 * k, 0.0) for k in range(41)]                # straight way out from 0 to 8 m


def _map(boxes, known=True):
    m = GlobalMap()
    if known:
        m.known |= {(i, j) for i in range(-15, 95) for j in range(-15, 16)}
    for cx, cy in boxes:                             # 25 x 25 cm box (about 4 x 4 cells)
        for i in range(round(cx * 10) - 2, round(cx * 10) + 2):
            for j in range(round(cy * 10) - 2, round(cy * 10) + 2):
                m.score[(i, j)] = 5
    return m


def _clearance(path, boxes):
    return min(math.hypot(x - cx, y - cy) for x, y in path for cx, cy in boxes)


def test_without_obstacles_it_follows_the_route():
    path = plan(_map([]), (7.5, 0.0), (0.0, 0.0), list(reversed(ROUTE)))
    assert path[-1] == (0.0, 0.0) and max(abs(y) for _, y in path) < 0.11


def test_wall_chooses_the_wide_gap_not_the_narrow_one():
    # wall of 3 boxes at x = 4 (y from -0.55 to 0.55) and another box at y = 1.26: 0.55 m gap above, free below
    boxes = [(4.0, -0.35), (4.0, 0.0), (4.0, 0.35), (4.0, 1.26)]
    path = plan(_map(boxes), (7.5, 0.0), (0.0, 0.0), list(reversed(ROUTE)))
    crossing = [y for x, y in path if abs(x - 4.0) < 0.05]
    assert crossing and all(y < -0.5 for y in crossing)
    assert _clearance(path, boxes) > 0.15 + PlanParams().radius


def test_prefers_known_cells_close_to_the_route():
    # two equal detours; only the lower one (y < 0) was seen free
    m = _map([(4.0, 0.0)], known=False)
    m.known |= {(i, j) for i in range(-15, 95) for j in range(-15, 2)}
    path = plan(m, (7.5, 0.0), (0.0, 0.0), list(reversed(ROUTE)))
    assert all(y < 0.1 for x, y in path if abs(x - 4.0) < 0.3)


def test_no_way_through_returns_none():
    wall = [(4.0, 0.25 * k) for k in range(-12, 13)]
    m = _map(wall)
    assert plan(m, (7.5, 0.0), (0.0, 0.0), list(reversed(ROUTE))) is None


def test_the_map_does_not_forget_and_a_removed_briefcase_disappears():
    m = GlobalMap()
    for _ in range(5):
        m.integrate([(40, 0)], [])
    assert (40, 0) in m.occupied()
    for _ in range(4):                               # seen free in 4 scans in a row (0.4 s)
        m.integrate([], [(40, 0)])
    assert (40, 0) not in m.occupied()


def test_is_fast():
    boxes = [(1.8, 0.5), (2.4, -0.4), (3.3, 0.2), (4.0, -0.6), (4.6, 0.6), (5.3, -0.1), (6.0, 0.7), (6.3, -0.6)]
    m = _map(boxes)
    t = time.perf_counter()
    for _ in range(5):
        plan(m, (7.5, 0.0), (0.0, 0.0), list(reversed(ROUTE)))
    assert (time.perf_counter() - t) / 5 < 0.1      # on the PC; on the Pi ~4 times more, every 0.5 s


def test_stuck_next_to_a_box_it_still_gets_out_without_driving_over_it():
    # the robot ended up 0.15 m from the box (less than the radius): there used to be no path (real test, 1 Dec)
    boxes = [(4.0, 0.3)]
    m = _map(boxes)
    path = plan(m, (4.0, 0.0), (0.0, 0.0), list(reversed(ROUTE)))
    assert path is not None and path[-1] == (0.0, 0.0)
    assert not any(m.cell(x, y) in m.occupied() for x, y in path)
