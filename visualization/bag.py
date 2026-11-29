"""Reads a ROS 2 recording on the laptop (no ROS needed) and lines up its sensors in time."""

from dataclasses import dataclass

import cv2
import numpy as np
from rosbags.highlevel import AnyReader

from .cloud import CONFIG, Intrinsics     # also makes software/src importable

from bringup.frames import StartFrame, scan_points      # noqa: E402

# End of each topic name.  The prefix changes: /d415 with the launch file of the robot,
# /camera/d415 when the camera node is started with ``ros2 run``.
TOPICS = {"depth": "d415/depth/image_rect_raw", "depth_info": "d415/depth/camera_info",
          "colour": "d415/color/image_raw/compressed", "colour_info": "d415/color/camera_info",
          "extrinsics": "d415/extrinsics/depth_to_color", "scan": "scan", "odom": "odometry/filtered",
          # Black and white: the left infrared imager, from which the depth is measured.
          "infra": "d415/infra1/image_rect_raw", "infra_info": "d415/infra1/camera_info"}
# Largest time difference to the depth image for a message to be used with it [s].
TOLERANCE = {"colour": 0.05, "infra": 0.05, "scan": 0.1, "odom": 0.05}


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def match_topics(names):
    """{key: topic name} for the topics of ``TOPICS`` present among ``names``."""
    out = {}
    for key, end in TOPICS.items():
        found = [n for n in names if n == "/" + end or n.endswith("/" + end)]
        if len(found) > 1:
            raise ValueError(f"several topics end in {end}: {found}")
        if found:
            out[key] = found[0]
    return out


def nearest(times, t, tolerance):
    """Index of the time closest to ``t`` (``times`` sorted), or None if farther than ``tolerance``."""
    if len(times) == 0:
        return None
    i = int(np.searchsorted(times, t))
    best = min((j for j in (i - 1, i) if 0 <= j < len(times)), key=lambda j: abs(times[j] - t))
    return best if abs(times[best] - t) <= tolerance else None


def _intrinsics(msg):
    k = np.array(msg.k, dtype=float)
    if k[0] <= 0:
        raise ValueError("the recording has a camera without calibration")
    return Intrinsics(k[0], k[4], k[2], k[5], int(msg.width), int(msg.height))


def _grey_rgb(msg):
    """Infrared image -> RGB, brightened (gamma 0.5) for the map: it is very dark indoors.

    Only for display; the recording keeps the original values.
    """
    if msg.encoding.lower() not in ("mono8", "8uc1", "y8"):
        raise ValueError(f"unsupported infrared encoding {msg.encoding}")
    grey = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width]
    bright = np.rint(255 * np.sqrt(grey / 255.0)).astype(np.uint8)
    return np.repeat(bright[:, :, None], 3, axis=2)


def _depth_metres(msg):
    if msg.encoding.lower() not in ("16uc1", "mono16") or msg.is_bigendian:
        raise ValueError(f"unsupported depth encoding {msg.encoding}")
    d = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width]
    return d.astype(np.float32) / 1000.0


@dataclass
class Frame:
    t: float                    # seconds since the first depth image
    depth: np.ndarray           # metres
    colour: np.ndarray = None   # H x W x 3 RGB, or None
    scan: tuple = None          # (angles, ranges) around the robot centre, or None
    pose: tuple = None          # (x, y, yaw) from the pose at the start of the recording, or None


class Recording:
    def __init__(self, path, config=CONFIG):
        import yaml
        lidar = yaml.safe_load(config.read_text())["social_nav_node"]["ros__parameters"]["lidar"]
        data = {k: [] for k in TOPICS}
        with AnyReader([path]) as reader:
            self.topics = match_topics([c.topic for c in reader.connections])
            missing = [k for k in ("depth", "depth_info") if k not in self.topics]
            if missing:
                raise ValueError(f"the recording lacks {[TOPICS[k] for k in missing]}")
            keys = {v: k for k, v in self.topics.items()}
            wanted = [c for c in reader.connections if c.topic in keys]
            for conn, _, raw in reader.messages(connections=wanted):
                data[keys[conn.topic]].append(reader.deserialize(raw, conn.msgtype))
        if not data["depth"] or not data["depth_info"]:
            raise ValueError("the recording has no depth images or no depth calibration")
        self.counts = {k: len(v) for k, v in data.items()}
        self.depth_intrinsics = _intrinsics(data["depth_info"][0])
        self.colour_intrinsics = _intrinsics(data["colour_info"][0]) if data["colour_info"] else None
        e = data["extrinsics"][0] if data["extrinsics"] else None
        self.extrinsics = None if e is None else (np.array(e.rotation, float), np.array(e.translation, float))
        # A black-and-white recording: the infrared image is used as the "colour".  It comes
        # from the imager the depth refers to, so there is no offset between them.
        self.grey = not data["colour"] and bool(data["infra"]) and bool(data["infra_info"])
        if self.grey:
            self.colour_intrinsics = _intrinsics(data["infra_info"][0])
            self.extrinsics = (np.eye(3).ravel(), np.zeros(3))
        self._infra = sorted(data["infra"], key=stamp)
        self._depth = sorted(data["depth"], key=stamp)
        # Sorted by the time in the header: an old latched message is simply never the nearest.
        self._colour = sorted(data["colour"], key=stamp)
        scans = sorted(data["scan"], key=stamp)
        self._scans = [scan_points(m.ranges, m.angle_min, m.angle_increment, m.range_min, m.range_max,
                                   lidar["x"], lidar["y"], lidar["yaw"], lidar["reversed"]) for m in scans]
        start, poses = StartFrame(), []
        odom = sorted(data["odom"], key=stamp)
        for m in odom:                                       # in order: it detects EKF restarts
            p, q = m.pose.pose.position, m.pose.pose.orientation
            yaw = np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            poses.append(start.update((p.x, p.y, float(yaw))))
        self.poses = poses
        self._times = {"colour": np.array([stamp(m) for m in self._colour]),
                       "infra": np.array([stamp(m) for m in self._infra]),
                       "scan": np.array([stamp(m) for m in scans]),
                       "odom": np.array([stamp(m) for m in odom])}

    def __len__(self):
        return len(self._depth)

    def frames(self):
        """One Frame per depth image, with the nearest colour, scan and pose in time."""
        t0 = stamp(self._depth[0])
        for msg in self._depth:
            t = stamp(msg)
            f = Frame(t - t0, _depth_metres(msg))
            i = {k: nearest(self._times[k], t, TOLERANCE[k]) for k in TOLERANCE}
            if i["colour"] is not None:
                bgr = cv2.imdecode(np.frombuffer(self._colour[i["colour"]].data, np.uint8), cv2.IMREAD_COLOR)
                f.colour = None if bgr is None else bgr[:, :, ::-1]
            if self.grey and i["infra"] is not None:
                f.colour = _grey_rgb(self._infra[i["infra"]])
            if i["scan"] is not None:
                f.scan = self._scans[i["scan"]]
            if i["odom"] is not None:
                f.pose = self.poses[i["odom"]]
            yield f
