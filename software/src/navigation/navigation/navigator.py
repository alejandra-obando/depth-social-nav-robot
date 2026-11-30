"""The whole conventional controller in one object, without ROS.

``Navigator.step`` receives what the sensors measured in the last control period
and returns the wheel command.  The ROS 2 node (``bringup``) and the MuJoCo
simulation (``simulation/run_conventional.py``) both call it, so the logic tested
in simulation is the logic that runs on the robot.

    tags, scan, depth, odometry
        -> PersonTracker (Kalman)          person distance and bearing
        -> ObstacleMap                     LiDAR + remembered depth points
        -> CornerConfirmer x 2             far corner (phase 1), start corner (phase 2), from the LiDAR
        -> CornerTag x 2                   the same corners from their wall AprilTags (front camera)
        -> StateMachine                    FOLLOW / LOST / APPROACH / SIGNAL / TURN_AROUND / GUIDE / WAIT_PERSON / DONE
        -> FollowController or GoToGoal    desired direction and speed
        -> VFH                             direction that avoids obstacles
        -> (v, omega)
"""

from dataclasses import dataclass, field

import numpy as np

from corners.corner_detector import CornerConfirmer
from corners.corner_tag import CornerTag, wall_offsets
from perception.obstacle_map import ObstacleMap
from perception.apriltag_detector import combine
from perception.person_tracker import PersonTracker, to_robot

from .controllers import FollowController, GoToGoal
from .diff_drive import wrap
from .state_machine import Inputs, State, StateMachine
from .vfh import VFH


@dataclass
class Observation:
    dt: float
    pose: tuple                    # odometry (x, y, yaw); the start pose is (0, 0, 0) facing the far corner
    tags: list = field(default_factory=list)      # TagObservation from both cameras
    scan: tuple = None             # (angles, ranges) when a new LiDAR scan arrived, else None
    depth: tuple = None            # (angles, ranges) of depth obstacle points, else None


@dataclass
class Command:
    v: float
    omega: float
    state: str
    phase: int
    alert: str = None              # sound to play now ("lost", "corner", "wait", "done") or None
    debug: dict = field(default_factory=dict)


@dataclass
class Params:
    # Tags (tag36h11, docs/tags/apriltags_todos_A4.pdf): the calf tags (back of the legs) are
    # seen by the front camera, the chest tags by the rear camera; any of them is the person.
    back_tag_ids: tuple = (0, 4)
    chest_tag_ids: tuple = (1, 5)
    # Corner tags, seen by the front camera: start corner (phase 2) and far corner (phase 1).
    # (left wall, right wall) as seen from the room looking into the corner.
    start_corner_tag_ids: tuple = (2, 6)
    far_corner_tag_ids: tuple = (3, 7)
    corner_tag_offset: float = 0.30   # corner to the centre of each corner tag, along its wall [m]
    # Room geometry, used only as loose priors for the corner detector.
    room_size: float = 7.0
    start_to_corner: float = 0.85     # distance from the start pose back to the start corner [m]
    # Following.
    follow_distance: float = 0.9
    v_follow: float = 0.22
    # Guiding.
    v_guide: float = 0.18
    home_radius: float = 0.25         # odometry distance that counts as "at the start" [m]
    # Turning.
    k_omega: float = 1.5
    omega_max: float = 1.0
    # State machine.
    lost_time: float = 0.5           # tag unseen this long -> LOST: the robot stops at once [s]
    wait_lost_time: float = 2.5
    signal_time: float = 3.0
    wait_distance: float = 1.2
    resume_distance: float = 1.0
    # Search when the person is lost: turn towards the last bearing for this many seconds,
    # then sweep in place at search_speed [rad/s] until the tag is seen again.
    search_after: float = 5.0
    search_speed: float = 0.35
    # Far corner: recognised when closer than this to the robot [m] ...
    far_corner_distance: float = 1.8
    # ... then the person steps aside and the robot drives on until its front edge is this far
    # from the corner [m], then gives the end-of-phase signal. A timeout stops the approach.
    approach_distance: float = 0.7
    front_edge: float = 0.163         # robot centre to its front edge [m]
    approach_timeout: float = 25.0
    # LiDAR corners are only accepted this close to where the odometry expects them [m]: wide, so
    # that it also works in a room that is not room_size x room_size (the corner tags avoid mistakes).
    far_corner_radius: float = 3.5
    home_corner_radius: float = 1.5
    # "Careful with the obstacles": said when VFH slows the robot below this speed factor.
    obstacle_speed: float = 0.5


def _pair(ids):
    """(left, right) from a list of corner tag IDs; a single ID counts as the left one."""
    ids = list(ids) + [-1, -1]
    return int(ids[0]), int(ids[1])


class Navigator:
    def __init__(self, params: Params = None):
        p = self.p = params or Params()
        self.tracker = PersonTracker()
        self.obstacles = ObstacleMap(person_radius=0.45)
        diag = p.room_size * np.sqrt(2) - p.start_to_corner
        self.far_corner = CornerConfirmer(max_distance=p.far_corner_distance, expected=(diag, 0.0),
                                          expected_radius=p.far_corner_radius)
        self.home_corner = CornerConfirmer(max_distance=p.start_to_corner + 0.6,
                                           expected=(-p.start_to_corner, 0.0), expected_radius=p.home_corner_radius)
        # In the start frame the far corner is straight ahead (+x) and the start corner behind (-x).
        self.far_tag = CornerTag(wall_offsets(*_pair(p.far_corner_tag_ids), (1.0, 0.0), p.corner_tag_offset))
        self.home_tag = CornerTag(wall_offsets(*_pair(p.start_corner_tag_ids), (-1.0, 0.0), p.corner_tag_offset))
        self.home = np.zeros(2)
        self.fsm = StateMachine(lost_time=p.lost_time, wait_lost_time=p.wait_lost_time, signal_time=p.signal_time,
                                wait_distance=p.wait_distance, resume_distance=p.resume_distance,
                                approach_timeout=p.approach_timeout)
        self.follow = FollowController(d_ref=p.follow_distance, v_max=p.v_follow)
        self.goto = GoToGoal(v_max=p.v_guide)
        self.vfh = VFH()
        self.started = False          # "start" said once, when the back tag is first seen
        self.near_obstacle = False

    @property
    def state(self):
        return self.fsm.state

    def step(self, obs: Observation) -> Command:
        p, pose, dt = self.p, obs.pose, obs.dt
        state = self.fsm.state
        self.tracker.predict(dt)
        self.obstacles.step(dt)

        # Person: only the tags of the current phase, from the camera that faces them. All the
        # person's tags seen in this period (e.g. both calves) make one measurement: their mean.
        cam, ids = ("front", p.back_tag_ids) if state.phase == 1 else ("rear", p.chest_tag_ids)
        person = combine(obs.tags, ids, cam)
        if person is not None:
            self.tracker.update(pose, person)
        for t in obs.tags:
            if t.camera == cam and t.tag_id in ids:
                continue
            if t.camera == "front" and state in (State.FOLLOW, State.APPROACH, State.APPROACH_BLOCKED):
                self.far_tag.update(pose, t)
            elif t.camera == "front" and state.phase == 2:
                self.home_tag.update(pose, t)
        if self.home_tag.confirmed:
            # The start pose was ``start_to_corner`` from the start corner, along the diagonal
            # (+x of the start frame): the tag corrects the odometry drift of the whole run.
            self.home = self.home_tag.corner + np.array([p.start_to_corner, 0.0])
        dist, bearing = self.tracker.relative(pose)
        dist = np.inf if dist is None else dist

        # Obstacles and corners.
        if obs.scan is not None:
            self.obstacles.add_scan(*obs.scan)
            if state in (State.FOLLOW, State.APPROACH, State.APPROACH_BLOCKED):
                self.far_corner.update(*obs.scan, pose)
            elif state in (State.GUIDE, State.WAIT_PERSON):
                self.home_corner.update(*obs.scan, pose)
        if obs.depth is not None:
            self.obstacles.add_depth(pose, *obs.depth)
        person_xy = None if self.tracker.position() is None else to_robot(pose, self.tracker.position())
        if state == State.APPROACH:
            person_xy = None      # the person is stepping aside: an obstacle like any other
        points = self.obstacles.points(pose, person_xy)

        rho, alpha = self.goto.polar(pose, self.home)
        # The LiDAR corrects the odometry drift at the end: the robot started
        # ``start_to_corner`` from the corner, so it stops when the corner is that close.
        corner_home = (self.home_corner.confirmed and rho < 0.8 and
                       self.home_corner.last.distance < p.start_to_corner + 0.05)
        far_corner = self.far_corner.confirmed or (self.far_tag.confirmed and
                                                   self.far_tag.distance(pose) < p.far_corner_distance)
        corner_xy = self._far_corner_xy()
        corner_edge = (np.inf if corner_xy is None else
                       float(np.hypot(corner_xy[0] - pose[0], corner_xy[1] - pose[1])) - p.front_edge)
        inputs = Inputs(person_age=self.tracker.age, person_distance=dist,
                        far_corner=far_corner, facing_home=abs(alpha) < 0.5,
                        home_reached=rho < p.home_radius or corner_home,
                        corner_reached=corner_edge <= p.approach_distance)
        alert = self.fsm.step(dt, inputs)
        state = self.fsm.state
        if alert == "corner":
            self.follow.reset()
        if state in (State.LOST, State.WAIT_PERSON) and self.tracker.initialised:
            # The person was just asked to wait: assume they stopped where they were last seen,
            # instead of extrapolating their last velocity (which would point the camera off them).
            self.tracker.x[2:] = 0.0
        if state == State.TURN_AROUND and self.fsm.time_in_state == 0.0:
            # From now on the person is tracked from the chest tag: start a fresh track.
            self.tracker = PersonTracker()

        v, omega, steer, speed = 0.0, 0.0, None, 0.0
        if state == State.FOLLOW and bearing is None:
            pass                                  # start-up: wait until the person's tag is seen
        elif state == State.FOLLOW:
            v, target = self.follow(dist, bearing, dt, self.tracker.radial_speed(pose))
            steer, speed = self.vfh(points, target)
            if steer is None:
                v, omega = 0.0, self._turn(target)
            else:
                v, omega = v * speed * max(0.0, np.cos(steer)), self._turn(steer)
        elif state == State.APPROACH and corner_xy is not None:
            # Drive to the far corner (go-to-goal with VFH) and stop approach_distance before it.
            c_rho, c_alpha = self.goto.polar(pose, corner_xy)
            steer, speed = self.vfh(points, c_alpha)
            if steer is None:
                omega = self._turn(c_alpha)
            else:
                v, omega = self.goto(max(corner_edge - p.approach_distance, 0.0), steer)
                v *= speed
        elif state == State.LOST:
            # Stop (the person is asked to stop) and point the front camera at them.
            omega = self._search(bearing, camera_angle=0.0)
        elif state == State.TURN_AROUND:
            omega = self._turn(alpha, limit=0.8)
        elif state == State.GUIDE:
            steer, speed = self.vfh(points, alpha)
            if steer is None:
                omega = self._turn(alpha)
            else:
                v, omega = self.goto(rho, steer)
                v *= speed
                if dist > p.resume_distance:      # slow down while the person falls behind
                    v *= float(np.clip((p.wait_distance - dist) / (p.wait_distance - p.resume_distance), 0.3, 1))
        elif state == State.WAIT_PERSON:
            # Stop and point the rear camera at the person.
            omega = self._search(bearing, camera_angle=np.pi)
        omega = float(np.clip(omega, -p.omega_max, p.omega_max))

        # Spoken alerts that are not state changes (the speaker limits how often they repeat).
        if not self.started and state == State.FOLLOW and bearing is not None:
            self.started, alert = True, alert or "start"
        near = steer is not None and speed < p.obstacle_speed and v > 0 and state != State.APPROACH
        if near and not self.near_obstacle:
            alert = alert or "obstacle"
        self.near_obstacle = near

        return Command(v=float(v), omega=omega, state=state.value, phase=state.phase, alert=alert,
                       debug=dict(person_distance=float(dist), person_bearing=bearing,
                                  person_age=float(self.tracker.age), rho=rho, alpha=alpha,
                                  steer=steer, vfh_speed=speed,
                                  far_corner_count=self.far_corner.count,
                                  home_corner_count=self.home_corner.count,
                                  far_tag_count=self.far_tag.count, home_tag_count=self.home_tag.count,
                                  corner_edge=corner_edge))

    def _far_corner_xy(self):
        """Far corner in the odometry frame: from its tag if seen, else from the LiDAR (or None)."""
        if self.far_tag.confirmed:
            return self.far_tag.corner
        if self.far_corner.confirmed and self.far_corner.last_odom is not None:
            return self.far_corner.last_odom
        return None

    def _search(self, bearing, camera_angle):
        """Turning speed that brings the person back into the view of the camera at ``camera_angle``.

        While the estimate is recent the robot turns towards it; once it is older than
        ``search_after`` it is no longer trusted and the robot sweeps slowly, in the
        direction where the person was last estimated, until the tag is seen again.
        """
        if bearing is None:
            return self.p.search_speed
        err = wrap(bearing - camera_angle)
        if self.tracker.age < self.p.search_after:
            # Centre the estimate in the camera (a 20 deg dead band left the person at the edge
            # of the D415's 65 deg view, unseen, for the whole 5 s).
            return float(np.clip(0.8 * err, -0.5, 0.5)) if abs(err) > 0.1 else 0.0
        return float(np.sign(err) or 1.0) * self.p.search_speed

    def _turn(self, angle, limit=None):
        lim = self.p.omega_max if limit is None else limit
        return float(np.clip(self.p.k_omega * angle, -lim, lim))
