"""Social navigation, step 1 (docs/architecture_v2.md §9): local LiDAR grid, front corridor and
blocking by dynamic objects. Pure Python. Inherits the corner manoeuvre from `CornerNavigation`.

  Grid        cells of `cell` m in the odom frame, only inside a window centred on the robot.
              Each occupied cell stores when it became occupied and its class; each cell seen free
              (ray tracing) stores when. Occupied and seen free less than `t_static` ago -> DYNAMIC
              (it appeared or moved); occupied for `t_static` without interruption outside the
              corridor -> STATIC.
              Cells that appear already inside the corridor without having been seen free: DYNAMIC
              (conservative). Except if they touch a STATIC cell (edge of the same object, uncovered as
              the robot moves): STATIC. And if the cell was STATIC less than `static_memory` ago (a
              grazing ray freed it): STATIC.
              But person-sized blobs whose centroid moves faster than `v_moving` are DYNAMIC as a
              whole (someone who was standing still and starts walking), even if they touched static cells.
              Points closer than `person_radius` to `state.person` (if fresh) are ignored.
  Corridor    rectangle in front of the robot (in FOLLOW it points towards the person).
  Rule 4/8    only in FOLLOW, APPROACH and GUIDE: >= `min_cells` dynamic cells in the corridor ->
              DYNAMIC_OBSTACLE and STOP. In DYNAMIC_BLOCKED time is counted per AREA: while the
              corridor stays occupied (by any cell) the counter does not restart; clear for `t_clear` ->
              OBSTACLE_CLEAR {"reason": "clear"}; occupied for `t_forced_static` -> the corridor cells
              become STATIC and OBSTACLE_CLEAR {"reason": "static"}.
  Hidden      FOLLOW and LOST: if the PC stopped seeing the tag (person `predicted`, younger than
              `hidden_age`) and there are >= `min_cells` occupied cells on the line of sight to them,
              someone stepped in between: DYNAMIC_OBSTACLE {"reason": "hides_the_person"} and STOP
              ("Excuse me"), instead of the PC declaring them lost and turning around to search. It is
              released when the PC sees them again (line clear for `t_clear`); if after 8 s they are
              still hidden, it lets go and no longer waits until it sees them.
  Old data    scan or odometry older than its limit do not update the grid. Stopping for that would
              be too aggressive (the LiDAR brake and the arbiter already protect): no new events are
              emitted and the inherited output is kept. In DYNAMIC_BLOCKED it stays in STOP, the 8 s
              deadline keeps running and the clear-corridor counter restarts (it has to be seen clear).

VFH avoidance (step 2). `core/vfh.py` is used with the occupied cells in base_link and the robot
              radius (0.163 m to the front) plus `vfh_margin`. If no direction is free: STOP (the FSM
              does not change).
  FOLLOW      >= `min_cells` STATIC cells in the corridor towards the person (including those
              reclassified after 8 s) -> OVERRIDE with VFH towards `state.person` (fresh), up to
              `v_avoid`. Back to PASS after `t_clear_avoid` with the corridor free of static cells.
              Without a fresh person there is no OVERRIDE.
  APPROACH    the same, with the corridor towards the corner; the VFH cmd replaces the one of the
              inherited manoeuvre (not during the 5 s wait, nor with an arrival event, nor closer than
              `no_avoid_within` to the tag).
  GUIDE       the backwards route belongs to `CornerNavigation._guide` (core/manoeuvre.py). If there are
              >= `min_cells` STATIC cells in the corridor towards the route point it is chasing
              (`_target`), VFH towards that point at the manoeuvre's `v_guide` (PASS mode) until
              `t_clear_avoid` with the corridor clear; then the route cmd comes back. No VFH while
              `fine_tuning` (arrival tag) or with an arrival event; dynamic blocking and STOP still apply.
              With `plan_in_guide` (the default) that is only a fallback: the grid feeds a map of the
              whole diagonal (`GlobalMap`, not erased when cells leave the window) and the return follows
              the cheapest path to the start (core/planner.py: known cells, close to the outbound route,
              away from obstacles), replanned every `t_replan`, along a curve with at most `w_plan` of turn.
DONE          STOP.

Pending: virtual depth scan in `_rays`.
"""
from __future__ import annotations

import logging
import math
import threading
from dataclasses import dataclass

from .events import Event, EventType
from .manoeuvre import CornerNavigation, ManoeuvreParams
from .navigation import Depth, NavOutput, Scan
from .planner import GlobalMap, PlanParams, diagnosis, plan
from .state import GlobalState, Mode, Pose, State
from .vfh import VFH

NEW, DYNAMIC, STATIC = "new", "dynamic", "static"
WITH_BLOCKING = (State.FOLLOW, State.APPROACH, State.GUIDE)


@dataclass(frozen=True)
class NavParams:
    cell: float = 0.10                  # [m]
    window: float = 4.0                 # [m] side of the square centred on the robot
    t_static: float = 1.0               # [s]
    t_clear: float = 0.5                # [s] clear corridor to unblock
    t_forced_static: float = 8.0        # [s] blocked -> the cells become static
    static_memory: float = 30.0         # [s] a STATIC cell freed by a grazing ray becomes STATIC again
                                        # if it is re-occupied before this deadline (if not: false "Excuse me")
    min_cells: int = 2                  # dynamic cells in the corridor needed to block (filters noise)
    # blobs that move: a person who was standing still (their cells already STATIC) and starts walking
    v_moving: float = 0.3               # [m/s] a blob faster than this is DYNAMIC as a whole
    t_moving: float = 0.4               # [s] minimum window to measure its displacement
    d_moving: float = 0.12              # [m] minimum displacement (the centroid noise is smaller)
    size_moving: float = 0.7            # [m] larger blobs (walls, rows of boxes) are not tracked
    # someone between the robot and the followed person hides the tag: stop and say excuse me, do not search
    hidden_check: bool = True
    hidden_age: float = 9.0             # [s] older prediction: nobody knows where they are any more (in the
                                        # exam a lost person is asked to stop; > t_forced_static)
    sight_half_width: float = 0.15      # [m] band around the robot -> person line
    sight_margin: float = 0.35          # [m] the band ends before the person (their own legs)
    # corridor, in base_link
    front: float = 0.163                # x of the front of the robot
    half_width: float = 0.153 + 0.08    # footprint + margin per side
    length: float = 0.6                 # from the front
    corridor_to_person: bool = True     # in FOLLOW the corridor points towards the person
    corridor_max_turn: float = 0.8      # [rad]
    person_radius: float = 0.45         # [m]
    # LD19 LiDAR relative to base_link
    laser_x: float = 0.089
    laser_yaw: float = -math.pi / 2
    free_subsample: int = 2             # free-space ray tracing every n rays
    free_range: float = 3.0             # [m] maximum to free cells
    # maximum ages [s]
    scan_age: float = 0.3
    odom_age: float = 0.5
    person_age: float = 0.5
    # VFH avoidance (FOLLOW, APPROACH, GUIDE)
    vfh_margin: float = 0.10            # [m] clearance on top of the robot radius
    v_avoid: float = 0.12               # [m/s]
    t_clear_avoid: float = 0.5          # [s] corridor without static cells to go back to PASS
    d_person_min: float = 0.6           # [m] FOLLOW with VFH does not get closer to the person
    off_route: float = 0.25             # [m] GUIDE farther from the route than this: passed points are skipped
    vfh_lookahead: float = 1.0          # [m] GUIDE: VFH aims at a route point at least this far
    forward_turn: float = 0.4           # [rad] more off than this: it only turns
    no_avoid_within: float = 1.1        # [m] APPROACH: closer to the tag there is no VFH (its stand and the
                                        # wall are not an obstacle to go around)
    # GUIDE with a map of the diagonal and a planned path (core/planner.py)
    plan_in_guide: bool = True          # False: the earlier return (backwards route + VFH)
    t_replan: float = 0.5               # [s]
    plan_lookahead: float = 0.5         # [m] chases the path point at this distance
    w_plan: float = 0.35                # [rad/s] maximum turn rate following the path (it was 0.5)
    turn_in_place: float = 1.4          # [rad] heading error from which it turns standing still (it was 0.6)
    plan_in_thread: bool = False        # True on the Pi (__main__): there a plan takes 50-120 ms, more than a
                                        # tick; the tick keeps the previous plan. Tests: inside the tick


class SocialNavigation(CornerNavigation):
    def __init__(self, params: NavParams = NavParams(),
                 manoeuvre: ManoeuvreParams = ManoeuvreParams()):
        super().__init__(manoeuvre)
        self.g = params
        self._occ: dict[tuple[int, int], list] = {}     # cell -> [t_first_occupied, class]
        self._free: dict[tuple[int, int], float] = {}   # cell -> t_last_free
        self._was_static: dict[tuple[int, int], float] = {}  # STATIC cell that was freed -> t when freed
        self._tracks: list[list[tuple[float, float, float]]] = []  # tracked blobs: [(t, x, y)]
        self._hidden_released = False                   # it already waited 8 s for whoever hides the person
        self._t_scan: int | None = None
        self._cor = (0.0, 0.0, 1.0, 0.0)                # origin (x, y) and direction (cos, sin) in odom
        self._t_block: float | None = None
        self._t_clear0: float | None = None
        self.vfh = VFH(radius=params.front, margin=params.vfh_margin)
        self._avoiding = False
        self._t_no_static: float | None = None
        self.map = GlobalMap(PlanParams(cell=params.cell))
        self.plan: list[tuple[float, float]] | None = None
        self._plan_thread: threading.Thread | None = None
        self._no_path = False                           # the last plan found no path
        self._t_plan: float | None = None

    # ------------------------------------------------------------------ tick
    def tick(self, scan, depth, odom: Pose | None, state: GlobalState) -> NavOutput:
        out = super().tick(scan, depth, odom, state)
        name = state.fsm.state
        t = state.t_ns / 1e9
        valid = self._update(scan, depth, odom, state, t)
        if name != State.DYNAMIC_BLOCKED:
            self._t_block = self._t_clear0 = None
        if name not in WITH_BLOCKING:
            self._avoiding, self._t_no_static = False, None
        if name == State.DONE:
            return NavOutput(Mode.STOP, cmd=(0.0, 0.0))
        if name == State.DYNAMIC_BLOCKED:
            return self._blocked(odom, state, t, valid)
        if name in (State.FOLLOW, State.LOST) and valid and self.g.hidden_check:
            p = state.person
            if p is not None and not p.predicted:
                self._hidden_released = False           # it saw them again: it may wait for them again
            n = 0 if self._hidden_released else self._cells_hiding(odom, p)
            if n >= self.g.min_cells:                   # the PC does not see them and something is in between
                return NavOutput(Mode.STOP, cmd=(0.0, 0.0), events=[
                    Event(EventType.DYNAMIC_OBSTACLE, {"cells": n, "reason": "hides_the_person"})])
        if name in WITH_BLOCKING and valid:
            dynamic, _ = self._corridor_cells()
            if dynamic >= self.g.min_cells:
                return NavOutput(Mode.STOP, cmd=(0.0, 0.0),
                                 events=[Event(EventType.DYNAMIC_OBSTACLE, {"cells": dynamic})])
        if name in WITH_BLOCKING and valid and not state.fsm.frozen:
            return self._avoid(out, odom, state, t)
        return out

    # ------------------------------------------------------------------ avoidance (FOLLOW, APPROACH, GUIDE)
    def _avoid(self, out: NavOutput, odom: Pose, state: GlobalState, t: float) -> NavOutput:
        g = self.g
        name = state.fsm.state
        follow, guide = name == State.FOLLOW, name == State.GUIDE
        v_cap = self.p.v_guide if guide else g.v_avoid
        if guide:                                       # chases the point of the return route
            if g.plan_in_guide and not out.events and self._target is not None:
                planned = self._follow_plan(odom, t)    # also closer than 1 m to the start (fine_tuning):
                if planned is not None:                 # only a seen arrival tag hands control back
                    return planned                      # to the manoeuvre (`_target` None)
            if out.events or self.fine_tuning or self._target is None:
                self._avoiding, self._t_no_static = False, None
                return out
            self._skip_passed(odom)
            goal = self._ahead(odom)
            remaining = math.hypot(goal[0] - odom.x, goal[1] - odom.y)
            # even if it faces away from the goal; and towards `_target`, where the manoeuvre goes when released
            cors = (self._corridor_towards(odom, goal, math.pi), self._corridor_towards(odom, self._target, math.pi))
        elif follow:
            p = state.person
            goal = (p.x, p.y) if p is not None and p.age <= g.person_age else None
            remaining = None if goal is None else math.hypot(goal[0] - odom.x, goal[1] - odom.y) - g.d_person_min
            cors = (self._cor,)
        else:
            goal = self._goal(state)
            at_tag = goal is not None and math.dist((odom.x, odom.y), goal) <= g.no_avoid_within
            if out.events or not self._waited or at_tag:   # arrived, waiting or already at the tag
                self._avoiding, self._t_no_static = False, None
                return out
            remaining = None if goal is None else math.hypot(goal[0] - odom.x, goal[1] - odom.y) - self.p.distance
            cors = (self._corridor_towards(odom, goal),)
        if goal is None:
            self._avoiding, self._t_no_static = False, None
            return out
        blocked = any(sum(o[1] == STATIC and self._cell_in_corridor(c, cor) for c, o in self._occ.items())
                      >= g.min_cells for cor in cors)
        if blocked:
            self._avoiding, self._t_no_static = True, None
        elif self._avoiding:
            self._t_no_static = t if self._t_no_static is None else self._t_no_static
            if t - self._t_no_static >= g.t_clear_avoid:
                self._avoiding = False
        if not self._avoiding:
            self.vfh.reset()
            return out
        cmd = self._vfh_cmd(odom, goal, remaining, v_cap)
        if cmd is None:
            return NavOutput(Mode.STOP, cmd=(0.0, 0.0))
        return NavOutput(Mode.OVERRIDE if follow else Mode.PASS, cmd=cmd)

    def _follow_plan(self, odom: Pose, t: float) -> NavOutput | None:
        """GUIDE: follows the path planned to the start over the map of the diagonal. None if there is no
        path (the earlier return takes over)."""
        g, p = self.g, self.p
        if self._t_plan is None or t - self._t_plan >= g.t_replan:
            self._t_plan = t
            args = ((odom.x, odom.y), self.route[0], list(reversed(self.route)))
            if not g.plan_in_thread:
                self._plan_worker(self.map, *args)
            elif self._plan_thread is None or not self._plan_thread.is_alive():
                self._plan_thread = threading.Thread(target=self._plan_worker, args=(self.map.snapshot(), *args),
                                                     name="return_plan", daemon=True)
                self._plan_thread.start()
        path = self.plan                # the other thread may change `self.plan`: it is read only once
        if not path:
            if not self._no_path and self._plan_thread is not None and self._plan_thread.is_alive():
                return NavOutput(cmd=(0.0, 0.0))     # the first plan of the return is still being computed
            return None                 # no path: the earlier return (with the `_i` the manoeuvre left)
        self._i = None                  # the manoeuvre looks for the closest route point every tick:
        here = (odom.x, odom.y)         # when it gets close to the start, it takes over
        k = min(range(len(path)), key=lambda j: math.dist(here, path[j]))
        while k < len(path) - 1 and math.dist(here, path[k]) < g.plan_lookahead:
            k += 1
        x, y = path[k]
        self._target = (x, y)
        e = math.atan2(math.sin(math.atan2(y - odom.y, x - odom.x) - odom.yaw),
                       math.cos(math.atan2(y - odom.y, x - odom.x) - odom.yaw))
        w = max(-g.w_plan, min(g.w_plan, p.kp_w * e))
        if abs(e) >= g.turn_in_place:   # the path is behind: turn standing still
            return NavOutput(cmd=(0.0, math.copysign(max(abs(w), p.w_min), w)))
        v = p.v_guide * (1.0 - abs(e) / g.turn_in_place)          # on a curve: slower the more it turns
        return NavOutput(cmd=(max(v, p.v_min), w))

    def _plan_worker(self, gmap, robot, start, route) -> None:
        log = logging.getLogger("robot_core")
        try:
            path = plan(gmap, robot, start, route)
        except Exception:                                       # no plan: the earlier return takes over
            log.exception("planner")
            path = None
        if path is None and not self._no_path:                  # once per streak: why there is no path
            log.warning("return plan: NO PATH (the earlier return takes over) %s", diagnosis(gmap, robot, start))
        self._no_path = path is None
        self.plan = path                # a single assignment: the tick sees the old plan or the new one

    def _skip_passed(self, odom: Pose) -> None:
        """With the detour the robot ends up farther than `lookahead` from the route points it passed
        sideways and the manoeuvre does not count them as reached: those already behind are skipped
        (projection on the segment), only while avoiding or farther than `off_route` from the route."""
        route, here = self.route, (odom.x, odom.y)
        if self._i is None or not (self._avoiding or min(math.dist(here, q) for q in route) > self.g.off_route):
            return
        while self._i > 0:
            ax, ay = route[self._i]
            bx, by = route[self._i - 1]
            if (here[0] - ax) * (bx - ax) + (here[1] - ay) * (by - ay) <= 0.0:
                break
            self._i -= 1
        self._target = route[self._i]

    def _ahead(self, odom: Pose) -> tuple[float, float]:
        """Route point after `_target` that is `vfh_lookahead` or more from the robot (or the start): the VFH
        goal. Aiming at `_target`, right next to the obstacle, makes the detour oscillate with the manoeuvre."""
        j = self._i
        while j > 0 and math.dist((odom.x, odom.y), self.route[j]) < self.g.vfh_lookahead:
            j -= 1
        return self.route[j]

    def _vfh_cmd(self, odom: Pose, goal, remaining: float, v_cap: float) -> tuple[float, float] | None:
        """go-to-goal with VFH towards `goal` (x, y in odom). None if there is no gap."""
        p, g = self.p, self.g
        c, s = math.cos(odom.yaw), math.sin(odom.yaw)
        points = []
        for cel in self._occ:
            dx, dy = (cel[0] + .5) * g.cell - odom.x, (cel[1] + .5) * g.cell - odom.y
            points.append((c * dx + s * dy, -s * dx + c * dy))
        dx, dy = goal[0] - odom.x, goal[1] - odom.y
        heading = math.atan2(-s * dx + c * dy, c * dx + s * dy)
        direction, factor = self.vfh(points, heading)
        if direction is None:
            return None
        w = max(-p.w_max, min(p.w_max, p.kp_w * direction))
        v = 0.0
        if abs(direction) < g.forward_turn:
            v = max(min(p.kp_v * remaining, v_cap), 0.0) * math.cos(direction) ** 2 * factor
            if v > 0 and factor > 0.2:
                v = max(v, p.v_min)
        elif abs(direction) > 0.1:
            w = math.copysign(max(abs(w), p.w_min), w)
        return (v, w)

    def _blocked(self, odom, state, t: float, valid: bool) -> NavOutput:
        g = self.g
        if self._t_block is None:
            self._t_block, self._t_clear0 = t, None
        stop = NavOutput(Mode.STOP, cmd=(0.0, 0.0))
        if valid:
            _, occupied = self._corridor_cells()
            hidden = self._cells_hiding(odom, state.person) >= g.min_cells
            if occupied or hidden:
                self._t_clear0 = None
            elif self._t_clear0 is None:
                self._t_clear0 = t
        else:
            self._t_clear0 = None
        if self._t_clear0 is not None and t - self._t_clear0 >= g.t_clear:
            return NavOutput(Mode.STOP, cmd=(0.0, 0.0),
                             events=[Event(EventType.OBSTACLE_CLEAR, {"reason": "clear"})])
        if t - self._t_block >= g.t_forced_static:
            if self._cells_hiding(odom, state.person) >= g.min_cells:
                self._hidden_released = True            # still hidden after 8 s: let the PC search for them
            for c, o in self._occ.items():
                if self._cell_in_corridor(c):
                    o[1] = STATIC
            return NavOutput(Mode.STOP, cmd=(0.0, 0.0),
                             events=[Event(EventType.OBSTACLE_CLEAR, {"reason": "static"})])
        return stop

    # ------------------------------------------------------------------ grid
    def _update(self, scan, depth, odom, state, t: float) -> bool:
        """Update the grid with the new scan. True if scan and odom are up to date."""
        g = self.g
        if scan is None or odom is None:
            return False
        if (state.t_ns - scan.t_ns) / 1e9 > g.scan_age or (state.t_ns - odom.t_ns) / 1e9 > g.odom_age:
            return False
        self._set_corridor(odom, state)
        if scan.t_ns != self._t_scan:       # the LD19 runs at 10 Hz and the tick at 20 Hz
            self._t_scan = scan.t_ns
            self._integrate(scan, depth, odom, state, t)
        return True

    def _rays(self, scan, depth, odom: Pose):
        """((x, y) of the sensor, [(angle, range, hit)]) in odom. A virtual depth scan (`depth`) will be
        added here, with its own origin: then return the origin per ray as well."""
        g = self.g
        sx = odom.x + g.laser_x * math.cos(odom.yaw)
        sy = odom.y + g.laser_x * math.sin(odom.yaw)
        a0 = odom.yaw + g.laser_yaw + scan.angle_min
        rmax = scan.range_max
        rays = []
        for i, r in enumerate(scan.ranges):
            hit = math.isfinite(r) and scan.range_min <= r < rmax
            if not hit and not (r >= rmax or r == math.inf):
                continue                    # NaN or below range_min: no information
            rays.append((a0 + i * scan.increment, r if hit else rmax / 2, hit))
        return (sx, sy), rays

    def _integrate(self, scan, depth, odom: Pose, state, t: float) -> None:
        g, res = self.g, self.g.cell
        occ, free = self._occ, self._free
        (sx, sy), rays = self._rays(scan, depth, odom)
        person = state.person
        if person is not None and person.age > g.person_age:
            person = None
        # window in cell indices
        m = g.window / 2
        ix0, ix1 = math.floor((odom.x - m) / res), math.floor((odom.x + m) / res)
        iy0, iy1 = math.floor((odom.y - m) / res), math.floor((odom.y + m) / res)
        # 1. cells occupied by this scan and its rays
        new: set[tuple[int, int]] = set()
        trace = []
        for k, (ang, r, hit) in enumerate(rays):
            c, s = math.cos(ang), math.sin(ang)
            if hit:
                px, py = sx + r * c, sy + r * s
                if person is not None and math.hypot(px - person.x, py - person.y) < g.person_radius:
                    pass                    # the followed person is not an obstacle
                else:
                    ix, iy = math.floor(px / res), math.floor(py / res)
                    if ix0 <= ix <= ix1 and iy0 <= iy <= iy1:
                        new.add((ix, iy))
            if k % g.free_subsample == 0:
                trace.append((c, s, min(r - res if hit else r, g.free_range)))
        # 2. freeing: cells between the sensor and the hit, seen free
        step = res * 0.75
        for c, s, d in trace:
            for j in range(1, int(d / step) + 1):
                x, y = sx + j * step * c, sy + j * step * s
                cel = (math.floor(x / res), math.floor(y / res))
                if cel in new or not (ix0 <= cel[0] <= ix1 and iy0 <= cel[1] <= iy1):
                    continue
                free[cel] = t
                o = occ.pop(cel, None)
                if o is not None and o[1] == STATIC:
                    self._was_static[cel] = t
        # 3. occupancy
        for cel in new:
            if cel in occ:
                continue
            tl = free.get(cel)
            recent = tl is not None and t - tl < g.t_static
            te = self._was_static.get(cel)
            if te is not None and t - te < g.static_memory:
                occ[cel] = [t, STATIC]          # edge of a fixed object that a grazing ray had freed
            elif (recent or self._cell_in_corridor(cel)) and self._static_edge(cel):
                occ[cel] = [t, STATIC]          # the edge of a static object is uncovered as the robot moves
            else:
                occ[cel] = [t, DYNAMIC if recent or self._cell_in_corridor(cel) else NEW]
        # 3b. blobs that move (a person who starts walking): all their cells DYNAMIC
        for cel in self._moving_blobs(new, t):
            occ[cel] = [t, DYNAMIC]
            self._was_static.pop(cel, None)
        # 4. person, pruning and static cells
        if person is not None:
            r2 = g.person_radius ** 2
            for cel in [c for c in occ if ((c[0] + .5) * res - person.x) ** 2
                        + ((c[1] + .5) * res - person.y) ** 2 < r2]:
                if occ.pop(cel)[1] == STATIC:        # the person walks past a fixed object: when they
                    self._was_static[cel] = t        # move away, the object is not a new obstacle
        for d in (occ, free, self._was_static):
            for cel in [c for c in d if not (ix0 <= c[0] <= ix1 and iy0 <= c[1] <= iy1)]:
                del d[cel]
        for cel, o in occ.items():
            if o[1] != STATIC and t - o[0] >= g.t_static and not self._cell_in_corridor(cel):
                o[1] = STATIC
        # 5. map of the whole diagonal (not pruned with the window)
        self.map.integrate([c for c, o in occ.items() if o[1] == STATIC],
                           [c for c, tl in free.items() if tl == t], (odom.x, odom.y))

    def _moving_blobs(self, new: set, t: float) -> list:
        """Groups the cells hit by this scan into blobs (8-neighbourhood) and tracks every person-sized
        blob between scans by its centroid (odom). Returns the cells of the blobs that moved faster than
        `v_moving` over at least `t_moving` s. Without this, someone who was standing still and starts
        walking spreads STATIC to every new cell (`_static_edge`) and the robot goes around them
        instead of stopping and saying excuse me."""
        g, res = self.g, self.g.cell
        pending, out, tracks = set(new), [], []
        previous = list(self._tracks)
        while pending:
            seed = pending.pop()
            comp, queue = [seed], [seed]
            while queue:
                cx, cy = queue.pop()
                for i in (-1, 0, 1):
                    for j in (-1, 0, 1):
                        v = (cx + i, cy + j)
                        if v in pending:
                            pending.discard(v)
                            comp.append(v)
                            queue.append(v)
            xs = [(c[0] + .5) * res for c in comp]
            ys = [(c[1] + .5) * res for c in comp]
            if max(max(xs) - min(xs), max(ys) - min(ys)) > g.size_moving:
                continue
            mx, my = sum(xs) / len(xs), sum(ys) / len(ys)
            j = min(range(len(previous)), key=lambda k: math.dist(previous[k][-1][1:], (mx, my)), default=None)
            hist = []
            if j is not None and math.dist(previous[j][-1][1:], (mx, my)) < 0.5:
                hist = previous.pop(j)
            hist = [h for h in hist if t - h[0] <= 1.0] + [(t, mx, my)]
            tracks.append(hist)
            old = [h for h in hist if t - h[0] >= g.t_moving]
            if old:
                t0, x0, y0 = old[0]
                d = math.hypot(mx - x0, my - y0)
                if d >= g.d_moving and d / (t - t0) >= g.v_moving:
                    out.extend(comp)
        self._tracks = tracks
        return out

    def _static_edge(self, cel) -> bool:
        """There is a STATIC neighbour cell (8-neighbourhood): the new cell is part of that object."""
        for i in (-1, 0, 1):
            for j in (-1, 0, 1):
                o = self._occ.get((cel[0] + i, cel[1] + j))
                if o is not None and o[1] == STATIC and (i or j):
                    return True
        return False

    # ------------------------------------------------------------------ corridor
    def _set_corridor(self, odom: Pose, state: GlobalState) -> None:
        g = self.g
        ang = 0.0
        previous = state.fsm.previous if state.fsm.state == State.DYNAMIC_BLOCKED else state.fsm.state
        p = state.person
        if g.corridor_to_person and previous == State.FOLLOW and p is not None and p.age <= g.person_age:
            dx, dy = p.x - odom.x, p.y - odom.y
            c, s = math.cos(odom.yaw), math.sin(odom.yaw)
            ang = math.atan2(-s * dx + c * dy, c * dx + s * dy)       # heading to the person in base_link
            ang = max(-g.corridor_max_turn, min(g.corridor_max_turn, ang))
        d = odom.yaw + ang
        self._cor = (odom.x + g.front * math.cos(odom.yaw), odom.y + g.front * math.sin(odom.yaw),
                     math.cos(d), math.sin(d))

    def _corridor_towards(self, odom: Pose, goal, max_turn: float | None = None) -> tuple[float, float, float, float]:
        """Corridor like `_cor`, pointing towards `goal` (x, y in odom), at most `max_turn`
        (by default `corridor_max_turn`) from the front of the robot."""
        g = self.g
        max_turn = g.corridor_max_turn if max_turn is None else max_turn
        ang = math.atan2(goal[1] - odom.y, goal[0] - odom.x) - odom.yaw
        ang = max(-max_turn, min(max_turn, math.atan2(math.sin(ang), math.cos(ang))))
        d = odom.yaw + ang
        return (odom.x + g.front * math.cos(odom.yaw), odom.y + g.front * math.sin(odom.yaw),
                math.cos(d), math.sin(d))

    def _cell_in_corridor(self, cel, cor=None) -> bool:
        res = self.g.cell
        fx, fy, c, s = cor or self._cor
        dx, dy = (cel[0] + .5) * res - fx, (cel[1] + .5) * res - fy
        u, v = dx * c + dy * s, -dx * s + dy * c
        return 0.0 <= u <= self.g.length and abs(v) <= self.g.half_width

    def _cells_hiding(self, odom: Pose | None, person) -> int:
        """Occupied cells (of any class) on the robot's line of sight to the person, if the PC stopped
        seeing their tag a short while ago (`predicted`): someone stepped in between. 0 if it sees them or
        there is nobody."""
        g = self.g
        if odom is None or person is None or not person.predicted or person.age > g.hidden_age:
            return 0
        x0, y0 = odom.x + g.front * math.cos(odom.yaw), odom.y + g.front * math.sin(odom.yaw)
        dx, dy = person.x - x0, person.y - y0
        length = math.hypot(dx, dy) - g.sight_margin
        if length <= 0.0:
            return 0
        c, s = dx / (length + g.sight_margin), dy / (length + g.sight_margin)
        n = 0
        for cel in self._occ:
            ex, ey = (cel[0] + .5) * g.cell - x0, (cel[1] + .5) * g.cell - y0
            u, v = ex * c + ey * s, -ex * s + ey * c
            n += 0.0 <= u <= length and abs(v) <= g.sight_half_width
        return n

    def _corridor_cells(self) -> tuple[int, bool]:
        """(dynamic or new cells in the corridor, whether any cell in the corridor is occupied)."""
        dyn, total = 0, 0
        for cel, o in self._occ.items():
            if self._cell_in_corridor(cel):
                total += 1
                dyn += o[1] != STATIC
        return dyn, total > 0
