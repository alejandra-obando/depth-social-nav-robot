"""ROS 2 node that runs the conventional controller on the robot.

Navigation consumes tracking packets and owns the only velocity publisher in the launch.
The exam uses Navigator's state machine and VFH. Short trials use bounded operator
leases. Source freshness and corridor clearance gate both paths at every tick.

It runs on top of the base robot of the second term (systemd service ``wallens``,
``launch/robot.launch.py`` of the wallens repository), which already provides:

    cmd_vel -> freno_lidar -> cmd_vel_safe -> wallens_driver -> wheels     (LiDAR brake always in between)
    /odom + /bno055/imu -> EKF -> odometry/filtered
    /scan (LD19, frame base_laser: x 0.089 m, yaw -90 deg: an object ahead is read at 90 deg)
    parada (std_msgs/Bool, transient_local): the driver stops while it is true

Subscribes (names are parameters, see config/social_nav.yaml)
    /social_nav/tracking  stamped detections and a follow intent from the tracking task
    /social_nav/enable    stamped speed lease for bounded trials
    depth image + camera_info   D415 depth   -> low obstacles
    scan                 sensor_msgs/LaserScan
    odometry/filtered    nav_msgs/Odometry    EKF of wheels + IMU
    parada               std_msgs/Bool        the controller pauses while it is true

Publishes
    cmd_vel             geometry_msgs/Twist   goes through freno_lidar before the wheels
    social_nav/state    std_msgs/String       current state, every control period (transient_local)
    social_nav/alert    std_msgs/String       sound to play when a state is entered (speaker_node)
"""

import json
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import Bool, String

from navigation.navigator import Navigator, Observation, Params
from navigation.interlock import decide, fresh
from perception.apriltag_detector import TagDetector, TagObservation
from perception.camera import Intrinsics, Mount
from perception.depth_obstacles import DepthObstacles

from .frames import StartFrame, scan_points

# Mount (x, y, z, yaw, pitch up) and nominal vertical FOV of each camera.  x, y from the
# middle of the wheel axle (base_link), z from the FLOOR (base_link is 36.25 mm above it).
# Taken from the MuJoCo model: measure them on the real robot and set them in the YAML.
CAMERAS = {"front_camera": (0.163, 0.0, 0.098, 0.0, 0.084, 42.0),
           "rear_camera": (-0.147, 0.0, 0.151, np.pi, 0.785, 34.7),
           "depth_camera": (0.163, 0.0, 0.072, 0.0, 0.084, 40.0)}
TOPICS = {"front_image": "d415/color/image_raw", "front_info": "d415/color/camera_info",
          "rear_image": "c270/image_raw", "rear_info": "c270/camera_info",
          "depth_image": "d415/depth/image_rect_raw", "depth_info": "d415/depth/camera_info",
          "scan": "scan", "odom": "odometry/filtered", "cmd_vel": "cmd_vel", "parada": "parada"}

def image_to_gray(msg: Image):
    """sensor_msgs/Image -> H x W uint8 grey image (without cv_bridge)."""
    buf = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    enc = msg.encoding.lower()
    if enc in ("mono8", "8uc1"):
        return buf[:, :msg.width]
    if enc in ("rgb8", "bgr8", "rgba8", "bgra8"):
        ch = 4 if enc.endswith("a8") else 3
        px = buf[:, :msg.width * ch].reshape(msg.height, msg.width, ch)[:, :, :3].astype(np.float32)
        w = np.array([0.299, 0.587, 0.114] if enc.startswith("rgb") else [0.114, 0.587, 0.299], np.float32)
        return (px @ w).astype(np.uint8)
    if enc in ("yuyv", "yuv422_yuy2"):
        return buf[:, 0:msg.width * 2:2]       # the Y (luma) bytes
    if enc in ("uyvy", "yuv422"):
        return buf[:, 1:msg.width * 2:2]
    raise ValueError(f"unsupported image encoding {msg.encoding}")


def depth_to_metres(msg: Image):
    enc = msg.encoding.lower()
    if enc in ("16uc1", "mono16"):
        d = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width]
        return d.astype(np.float32) / 1000.0
    if enc == "32fc1":
        return np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.step // 4)[:, :msg.width]
    raise ValueError(f"unsupported depth encoding {msg.encoding}")


def yaw_of(q):
    return float(np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


def tag_sizes(params, back, chest, corner):
    """{tag_id: black square side [m]} for every tag the controller uses."""
    sizes = {}
    for ids, size in ((params.back_tag_ids, back), (params.chest_tag_ids, chest),
                      (params.start_corner_tag_ids, corner), (params.far_corner_tag_ids, corner)):
        sizes.update({int(i): float(size) for i in ids if int(i) >= 0})
    return sizes


def stamp(msg):
    t = msg.header.stamp
    return t.sec + t.nanosec * 1e-9


class SensorTask(Node):
    def __init__(self, name):
        super().__init__(name)
        self.mode = self.declare_parameter("mode", "exam").value
        P = Params()
        # Every field of navigation.navigator.Params is a ROS parameter with the same name.
        for name, default in vars(P).items():
            self.declare_parameter(name, default)
        params = Params(**{n: self.get_parameter(n).value for n in vars(P)})
        self.declare_parameter("control_rate", 20.0)
        self.declare_parameter("camera_rate", 10.0)
        self.declare_parameter("depth_rate", 6.0)        # plan: 5-8 Hz
        self.declare_parameter("use_depth", True)        # false if the Pi cannot keep up (LiDAR only)
        self.declare_parameter("corner_rate", 3.0)      # front images per second in phase 2 (start corner tag)
        # Black square of the printed tags [m] (docs/tags/apriltags_todos_A4.pdf).
        self.declare_parameter("back_tag_size", 0.08)     # calves
        self.declare_parameter("chest_tag_size", 0.12)
        self.declare_parameter("corner_tag_size", 0.15)
        self.declare_parameter("tag_decimate", 2.0)
        # LD19 pose on the second-term robot (robot.launch.py, TF base_link -> base_laser).
        self.declare_parameter("lidar.x", 0.089)
        self.declare_parameter("lidar.y", 0.0)
        self.declare_parameter("lidar.yaw", -1.5708)
        self.declare_parameter("lidar.reversed", False)
        for k, v in TOPICS.items():
            self.declare_parameter(f"topics.{k}", v)
        for cam, values in CAMERAS.items():
            for k, v in zip(("x", "y", "z", "yaw", "pitch", "fovy_deg"), values):
                self.declare_parameter(f"{cam}.{k}", float(v))
        T = {k: self.get_parameter(f"topics.{k}").value for k in TOPICS}

        self.params = params
        self.mounts = {c: Mount.from_angles(*[self.get_parameter(f"{c}.{k}").value
                                              for k in ("x", "y", "z", "yaw", "pitch")]) for c in CAMERAS}
        self.detectors = {}          # "front"/"rear" -> TagDetector, created when camera_info arrives
        self.topics = T
        self.last_image = {"front": 0., "rear": 0., "depth": 0.}

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def source_stamp(self, msg, limit):
        ts = stamp(msg)
        return ts if fresh(self.now(), ts, limit) else 0.

    def _intrinsics(self, msg: CameraInfo, cam):
        K = np.array(msg.k, dtype=float)
        if K[0] > 0:
            return Intrinsics(K[0], K[4], K[2], K[5], msg.width, msg.height)
        # Uncalibrated camera: use the nominal field of view (calibrate before the exam!).
        fovy = self.get_parameter(f"{cam}_camera.fovy_deg").value
        self.get_logger().warn(f"{cam} camera has no calibration, using fovy = {fovy} deg")
        return Intrinsics.from_fov(msg.width, msg.height, fovy)

    def on_info(self, cam, msg):
        if cam == "depth":
            if self.depth is None:
                self.depth = DepthObstacles(self._intrinsics(msg, cam), self.mounts["depth_camera"])
            return
        if cam not in self.detectors:
            sizes = tag_sizes(self.params, **{k: self.get_parameter(f"{k}_tag_size").value
                                              for k in ("back", "chest", "corner")})
            self.detectors[cam] = TagDetector(cam, self._intrinsics(msg, cam), self.mounts[f"{cam}_camera"],
                                              tag_size=sizes, ids=tuple(sizes),
                                              decimate=self.get_parameter("tag_decimate").value)
            self.get_logger().info(f"{cam} tag detector ready")

    def _due(self, cam, rate_name):
        now = time.monotonic()
        rate = self.get_parameter(rate_name).value
        # The camera driver may deliver the next nominal frame a few ms early.
        if now - self.last_image[cam] < 0.95 / rate:
            return False
        self.last_image[cam] = now
        return True


class SocialNavNode(SensorTask):
    def __init__(self):
        super().__init__("social_nav_node")
        T = self.topics
        self.nav = Navigator(self.params)
        self.data = {}
        self.odom_stamp = self.depth_stamp = self.scan_stamp = self.intent_stamp = 0.
        self.clear_scan = self.clear_depth = 0.
        self.order = 0.
        self.wait = True
        self.depth = None
        self.tags, self.scan, self.depth_pts = [], None, None
        self.start = StartFrame()
        self.pose = None
        self.parada = False
        self.last_tick = None

        q = qos_profile_sensor_data
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, "/social_nav/tracking", self.on_tracking, 1)
        self.create_subscription(TwistStamped, "/social_nav/enable", self.on_enable, 1)
        self.trace = self.create_publisher(String, "/social_nav/decision", 10)
        self.create_subscription(CameraInfo, T["depth_info"], lambda m: self.on_info("depth", m), q)
        self.create_subscription(Image, T["depth_image"], self.on_depth, q)
        self.create_subscription(LaserScan, T["scan"], self.on_scan, q)
        self.create_subscription(Odometry, T["odom"], self.on_odom, 10)
        # /parada is published transient_local (kept for late subscribers) or volatile: listen to both.
        self.create_subscription(Bool, T["parada"], self.on_parada, latched)
        self.create_subscription(Bool, T["parada"], self.on_parada, 10)
        self.cmd_pub = self.create_publisher(Twist, T["cmd_vel"], 10)
        self.state_pub = self.create_publisher(String, "social_nav/state", latched)
        self.alert_pub = self.create_publisher(String, "social_nav/alert", 10)
        self.create_timer(1.0 / self.get_parameter("control_rate").value, self.tick)
        self.get_logger().info("social_nav_node ready: waiting for odometry/filtered and camera_info")

    # --- inputs ------------------------------------------------------------------------
    def on_depth(self, msg):
        if self.depth is not None and self.get_parameter("use_depth").value and self._due("depth", "depth_rate"):
            image = depth_to_metres(msg)
            h, w = image.shape
            roi = image[h//2:3*h//4, w//4:3*w//4]
            valid = np.isfinite(roi) & (roi > self.depth.min_range)
            # Require coverage across the lower forward view, including its centre.
            coverage = all(tile.size and tile.mean() >= 0.5 for tile in np.array_split(valid, 3, axis=1))
            self.depth_stamp = self.source_stamp(msg, .30) if coverage else 0.
            self.depth_pts = self.depth.points(image)
            self.clear_depth = self.clearance(self.depth_pts)

    def clearance(self, points):
        angle, radius = points
        x, y = radius * np.cos(angle), radius * np.sin(angle)
        corridor = (x >= 0) & (abs(y) <= 0.183)
        return float(np.min(x[corridor], initial=100.0)) - self.params.front_edge

    def on_enable(self, msg):
        self.intent_stamp = self.source_stamp(msg, .25)
        self.order = msg.twist.linear.x
        if not np.isfinite(self.order) or self.order <= 0:
            self.intent_stamp = 0.

    def on_tracking(self, msg):
        packet = json.loads(msg.data)
        if fresh(self.now(), packet["stamp"], 0.25):
            self.tags.extend(TagObservation(**t) for t in packet["tags"])
        else:
            packet["status"] = "stale"
        self.data[packet["camera"]] = packet

    def on_scan(self, msg: LaserScan):
        g = self.get_parameter
        self.scan = scan_points(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max,
                                g("lidar.x").value, g("lidar.y").value, g("lidar.yaw").value,
                                g("lidar.reversed").value)

        angles, ranges = self.scan
        forward = angles[np.abs(angles) <= np.deg2rad(40)]
        covered = len(forward) >= 10 and all(np.histogram(forward, bins=np.deg2rad([-40,-20,0,20,40]))[0])
        self.scan_stamp = self.source_stamp(msg, .30) if covered else 0.
        self.clear_scan = self.clearance(self.scan)

    def on_odom(self, msg: Odometry):
        p = msg.pose.pose
        self.odom_stamp = self.source_stamp(msg, .25) if np.isfinite([p.position.x, p.position.y, yaw_of(p.orientation)]).all() else 0.
        if not self.odom_stamp:
            return
        first = self.start.origin is None
        resets = self.start.resets
        self.pose = self.start.update((p.position.x, p.position.y, yaw_of(p.orientation)))
        if first:
            self.get_logger().info("start pose stored: the far corner is straight ahead")
        elif self.start.resets != resets:
            self.get_logger().warn("odometry jumped (EKF restarted?): start frame re-anchored")

    def on_parada(self, msg: Bool):
        if msg.data != self.parada:
            self.get_logger().warn("parada: controller paused" if msg.data else "parada released")
        self.parada = msg.data

    # --- control loop --------------------------------------------------------------------
    def tick(self):
        now = time.monotonic()
        dt = 0.05 if self.last_tick is None else float(np.clip(now - self.last_tick, 0.01, 0.2))
        self.last_tick = now
        t = self.now()
        phase = self.nav.state.phase
        cam = "rear" if self.mode == "guide" or (self.mode == "exam" and phase == 2) else "front"
        packet = self.data.get(cam, {})
        person_stamp = packet.get("stamp", 0.)
        status = packet.get("status", "stale")
        dist = packet.get("distance")
        v = w = 0.
        state = self.mode
        intent_stamp = self.intent_stamp
        if self.mode == "exam":
            intent_stamp = t
            if self.pose is not None and not self.parada:
                cmd = self.nav.step(Observation(dt, self.pose, self.tags, self.scan, self.depth_pts))
                v, w, state = cmd.v, cmd.omega, cmd.state
                if self.nav.state.phase != phase:
                    status = "stale"
                if cmd.alert:
                    self.alert_pub.publish(String(data=cmd.alert))
        elif self.mode == "follow":
            v = min(packet.get("v", 0.), self.order)
            w = packet.get("omega", 0.) if self.order > 0 else 0.
        elif self.mode in ("navigation", "guide"):
            v = self.order
        else:
            raise ValueError(self.mode)
        if dist is None or not np.isfinite(dist) or dist <= 0:
            status = "lost" if status == "valid" else status
        if self.mode == "guide" or (self.mode == "exam" and phase == 2):
            if status != "valid" or not fresh(t, person_stamp, 0.25) or dist is None or dist >= self.params.wait_distance:
                self.wait = True
            elif dist <= self.params.resume_distance:
                self.wait = False
            if self.wait and status == "valid":
                status = "wait"
        self.tags, self.scan, self.depth_pts = [], None, None
        trial = self.mode != "exam"
        clearance = min(self.clear_depth, self.clear_scan)
        t = self.now()
        speed, turn, reason = decide(t, self.mode, v, w, intent_stamp, self.scan_stamp,
                                     self.depth_stamp, self.odom_stamp, clearance, status,
                                     person_stamp, self.parada, 0.05 if trial else self.params.v_follow,
                                     0.35 if trial else self.params.omega_max)
        tw = Twist()
        tw.linear.x, tw.angular.z = speed, turn
        self.cmd_pub.publish(tw)
        self.state_pub.publish(String(data=state))
        self.trace.publish(String(data=json.dumps(dict(t=t, mode=self.mode, camera=cam, state=state,
            person=status if fresh(t, person_stamp, .25) else "stale", person_stamp=person_stamp,
            distance=dist, intent=[v,w], intent_stamp=intent_stamp, scan_stamp=self.scan_stamp,
            depth_stamp=self.depth_stamp, odom_stamp=self.odom_stamp, scan_m=self.clear_scan,
            depth_m=self.clear_depth, cmd=[speed,turn], reason=reason))))


def main():
    # Without rclpy's signal handler Ctrl+C arrives as KeyboardInterrupt with the context
    # still alive, so the final zero cmd_vel can be published (as in mision_frutas.py).
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = SocialNavNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.cmd_pub.publish(Twist())        # stop the robot
            time.sleep(0.2)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
