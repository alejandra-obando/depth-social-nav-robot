"""Map of the whole diagonal and the path back to the start (GUIDE). Pure Python.

  GlobalMap    whatever the local grid (social_navigation) marks as STATIC is kept here in the odom frame
               and is not erased when it leaves the 4 x 4 m window: on the way back the robot knows the
               obstacles of the way out. Each cell has a score: +1 per scan in which it is static, -1 per
               scan in which a ray sees it free (a briefcase that was removed ends up disappearing). Cells
               seen free at least once (or driven over by the robot) are remembered as known.
  plan         value iteration (A*: Dijkstra from the start to the robot, guided by the straight-line
               distance) over a cost grid:
               each cell costs its length times
                 1 + k_unknown (never seen free: prefers where it has already been)
                   + k_route * distance to the outbound route (does not leave the diagonal)
                   + k_clearance * closeness to an obstacle (prefers wide gaps)
               and is forbidden closer than `radius` to an obstacle (the robot does not fit).
               Returns the path [(x, y)] from the robot to the start, in odom.
"""
from __future__ import annotations

import heapq
import math
from dataclasses import dataclass

Cell = tuple[int, int]
NEIGHBOURS = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
              (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2))]


@dataclass(frozen=True)
class PlanParams:
    cell: float = 0.10              # [m] same as the local grid
    radius: float = 0.163 + 0.06    # [m] robot radius + margin: closer to an obstacle is forbidden
    clearance: float = 0.35         # [m] beyond `radius`, closeness costs up to here
    k_clearance: float = 4.0
    k_route: float = 2.0            # per metre of distance to the outbound route
    route_max: float = 1.5          # [m] the distance to the route saturates here
    k_unknown: float = 1.0
    box_margin: float = 1.5         # [m] around the route and the robot: area where planning happens
    escape: float = 0.35            # [m] near the robot and the start, closer than `radius` to an obstacle is
    k_escape: float = 20.0          # not forbidden but costs this much: if it got stuck next to something, it gets out
    score_max: int = 5              # cap of the score of an occupied cell
    score_occupied: int = 2         # from here on the cell is an obstacle for planning


class GlobalMap:
    def __init__(self, p: PlanParams = PlanParams()):
        self.p = p
        self.score: dict[Cell, int] = {}
        self.known: set[Cell] = set()
        self._cache: dict = {}                     # distance fields: recomputed only when the obstacles
                                                   # or the route change (on the Pi this is the slow part)

    def integrate(self, static, free_now, robot_xy: tuple[float, float] | None = None) -> None:
        """One scan: `static` = STATIC cells of the local grid, `free_now` = cells that a ray of this
        scan saw free."""
        sm = self.p.score_max
        for c in static:
            self.score[c] = min(self.score.get(c, 0) + 1, sm)
        for c in free_now:
            self.known.add(c)
            s = self.score.get(c)
            if s is not None:
                if s <= 1:
                    del self.score[c]
                else:
                    self.score[c] = s - 1
        if robot_xy is not None:                   # where the robot has been is free
            r = self.p.cell
            ix, iy = math.floor(robot_xy[0] / r), math.floor(robot_xy[1] / r)
            for i in (-1, 0, 1):
                for j in (-1, 0, 1):
                    self.known.add((ix + i, iy + j))

    def snapshot(self) -> GlobalMap:
        """Copy to plan in another thread while the tick keeps integrating scans (shares the cache:
        only the planning thread writes it)."""
        m = GlobalMap.__new__(GlobalMap)
        m.p, m._cache = self.p, self._cache
        m.score, m.known = dict(self.score), set(self.known)
        return m

    def occupied(self) -> set[Cell]:
        return {c for c, s in self.score.items() if s >= self.p.score_occupied}

    def cell(self, x: float, y: float) -> Cell:
        return math.floor(x / self.p.cell), math.floor(y / self.p.cell)

    def centre(self, c: Cell) -> tuple[float, float]:
        return (c[0] + .5) * self.p.cell, (c[1] + .5) * self.p.cell


def _wavefront(sources, limit: float, box, blocked=frozenset()) -> dict[Cell, float]:
    """Distance [cells] from every cell of the box to the closest source, up to `limit`."""
    (x0, y0, x1, y1) = box
    d = {c: 0.0 for c in sources}
    queue = [(0.0, c) for c in d]
    heapq.heapify(queue)
    while queue:
        dc, c = heapq.heappop(queue)
        if dc > d.get(c, math.inf):
            continue
        for dx, dy, w in NEIGHBOURS:
            n = (c[0] + dx, c[1] + dy)
            nd = dc + w
            if nd > limit or not (x0 <= n[0] <= x1 and y0 <= n[1] <= y1) or n in blocked:
                continue
            if nd < d.get(n, math.inf):
                d[n] = nd
                heapq.heappush(queue, (nd, n))
    return d


def _route_cells(gmap: GlobalMap, route) -> set[Cell]:
    out = set()
    step = gmap.p.cell / 2
    for (ax, ay), (bx, by) in zip(route, route[1:]):
        n = max(1, int(math.hypot(bx - ax, by - ay) / step))
        for k in range(n + 1):
            out.add(gmap.cell(ax + (bx - ax) * k / n, ay + (by - ay) * k / n))
    if len(route) == 1:
        out.add(gmap.cell(*route[0]))
    return out


def diagnosis(gmap: GlobalMap, robot, start) -> str:
    """For the log when there is no path: obstacles in the map and how close they are to the robot and the start."""
    occ = gmap.occupied()
    def free(q):
        c = gmap.cell(*q)
        return min((math.hypot(c[0] - o[0], c[1] - o[1]) * gmap.p.cell for o in occ), default=math.inf)
    return (f"robot=({robot[0]:.2f},{robot[1]:.2f}) start=({start[0]:.2f},{start[1]:.2f}) "
            f"occupied_cells={len(occ)} closest_obstacle: to the robot {free(robot):.2f} m, "
            f"to the start {free(start):.2f} m (radius {gmap.p.radius:.2f} m)")


def plan(gmap: GlobalMap, robot: tuple[float, float], start: tuple[float, float], route,
         extra_occupied=()) -> list[tuple[float, float]] | None:
    """Path [(x, y)] from `robot` to `start` (cell centres, the last one is `start`), or None if there is none."""
    p, r = gmap.p, gmap.p.cell
    points = list(route) + [robot, start]
    m = p.box_margin
    box = (math.floor((min(q[0] for q in points) - m) / r), math.floor((min(q[1] for q in points) - m) / r),
           math.floor((max(q[0] for q in points) + m) / r), math.floor((max(q[1] for q in points) + m) / r))
    occ = gmap.occupied() | set(extra_occupied)
    occ = frozenset(c for c in occ if box[0] <= c[0] <= box[2] and box[1] <= c[1] <= box[3])
    cache = gmap._cache
    key = (occ, box)
    if cache.get("obs", (None,))[0] != key:
        cache["obs"] = (key, _wavefront(occ, (p.radius + p.clearance) / r, box))
    d_obs = cache["obs"][1]
    key = (tuple(map(tuple, route)), box)
    if cache.get("route", (None,))[0] != key:
        cache["route"] = (key, _wavefront(_route_cells(gmap, route), p.route_max / r, box))
    d_route = cache["route"][1]
    rad = p.radius / r
    origin, goal = gmap.cell(*robot), gmap.cell(*start)
    known, memo = gmap.known, {}
    no_cost = object()

    esc = p.escape / r

    def near(c: Cell) -> bool:
        return math.hypot(c[0] - origin[0], c[1] - origin[1]) <= esc or \
            math.hypot(c[0] - goal[0], c[1] - goal[1]) <= esc

    def cost(c: Cell) -> float | None:              # each cell is computed only once per plan
        k = memo.get(c, no_cost)
        if k is not no_cost:
            return k
        do = d_obs.get(c, math.inf)
        if do < rad and c not in (origin, goal) and (c in occ or not near(c)):
            k = None                                # an occupied cell is never driven over
        else:
            k = 1.0 + (p.k_escape if do < rad else 0.0)
            if c not in known:
                k += p.k_unknown
            k += p.k_route * min(d_route.get(c, math.inf) * r, p.route_max)
            if do < rad + p.clearance / r:
                k += p.k_clearance * (rad + p.clearance / r - do) / (p.clearance / r)
        memo[c] = k
        return k

    # Dijkstra from the goal: value = cost to reach the start (value iteration over the grid).
    # A*: the queue is ordered by value + straight-line distance to the robot (each cell costs at least 1
    # per its length, so it never overestimates and the path is the same as without it, exploring much less)
    ox, oy = origin
    h = lambda c: math.hypot(c[0] - ox, c[1] - oy)
    value = {goal: 0.0}
    nxt: dict[Cell, Cell] = {}
    queue = [(h(goal), 0.0, goal)]
    while queue:
        _, v, c = heapq.heappop(queue)
        if c == origin:
            break
        if v > value.get(c, math.inf):
            continue
        kc = cost(c)
        if kc is None:
            continue
        for dx, dy, w in NEIGHBOURS:
            n = (c[0] + dx, c[1] + dy)
            if not (box[0] <= n[0] <= box[2] and box[1] <= n[1] <= box[3]):
                continue
            if dx and dy and ((c[0] + dx, c[1]) in occ or (c[0], c[1] + dy) in occ):
                continue                            # without cutting the corners of an obstacle
            kn = cost(n)
            if kn is None:
                continue
            nv = v + w * (kc + kn) / 2
            if nv < value.get(n, math.inf):
                value[n] = nv
                nxt[n] = c
                heapq.heappush(queue, (nv + h(n), nv, n))
    if origin not in value:
        return None
    path, c = [], origin
    while c != goal:
        c = nxt[c]
        path.append(gmap.centre(c))
    path[-1:] = [tuple(start)]
    return path
