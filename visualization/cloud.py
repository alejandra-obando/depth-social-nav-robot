"""Geometry of the map: D415 depth image and LD19 scan -> 3-D points.

It does not depend on where the data comes from (simulation or a recording).

All points are in the **floor frame** of the robot: x forward, y left, z up from the
FLOOR, origin below the middle of the wheel axle.  It is ``base_link`` moved down
36.25 mm, and it is the convention of the camera poses in
``software/src/bringup/config/social_nav.yaml``.
"""

from pathlib import Path

import numpy as np
import yaml

from simulation.software_path import add_software_to_path

add_software_to_path()

from perception.camera import Intrinsics, Mount     # noqa: E402,F401

CONFIG = Path(__file__).resolve().parent.parent / "software" / "src" / "bringup" / "config" / "social_nav.yaml"
# Height of the LD19 scan plane above the floor [m].  The YAML has no z for the LiDAR; this is
# the TF of launch/robot.launch.py in the wallens repository.
LIDAR_HEIGHT = 0.163


def load_mounts(path=CONFIG):
    """Pose of each camera on the robot, from the parameters the robot runs with."""
    params = yaml.safe_load(Path(path).read_text())["social_nav_node"]["ros__parameters"]
    return {name: Mount.from_angles(*[float(params[name][k]) for k in ("x", "y", "z", "yaw", "pitch")])
            for name in ("depth_camera", "front_camera", "rear_camera")}


def depth_to_cloud(depth, intrinsics, mount, min_range=0.15, max_range=3.0, stride=1):
    """Depth image [m] (0, nan or inf = no data) -> N x 3 points in the floor frame.

    Nothing is filtered by height: the floor is part of the map.
    """
    z = np.asarray(depth, dtype=float)
    if z.shape != (intrinsics.height, intrinsics.width):
        raise ValueError(f"depth image is {z.shape}, the calibration is for "
                         f"{(intrinsics.height, intrinsics.width)}")
    v, u = np.mgrid[0:z.shape[0]:stride, 0:z.shape[1]:stride]
    z = z[v, u]
    ok = np.isfinite(z) & (z > min_range) & (z < max_range)
    u, v, z = u[ok], v[ok], z[ok]
    # Optical frame: x right, y down, z out of the lens.
    optical = np.stack([(u - intrinsics.cx) / intrinsics.fx * z,
                        (v - intrinsics.cy) / intrinsics.fy * z, z], 1)
    return mount.to_robot(optical).reshape(-1, 3)


def lidar_to_cloud(angles, ranges, height=LIDAR_HEIGHT):
    """LiDAR returns around the robot centre (angle [rad], range [m]) -> N x 3, in scan order.

    For a real LaserScan, get the angles and ranges from ``bringup.frames.scan_points``,
    the same conversion the robot uses.
    """
    a, r = np.asarray(angles, dtype=float), np.asarray(ranges, dtype=float)
    ok = np.isfinite(a) & np.isfinite(r)
    a, r = a[ok], r[ok]
    return np.stack([r * np.cos(a), r * np.sin(a), np.full(len(a), height)], 1)


def split_line(points, max_gap=0.15):
    """Cut an ordered scan into the pieces that can be drawn as a line (no jumps over ``max_gap``)."""
    if len(points) == 0:
        return []
    cuts = np.flatnonzero(np.linalg.norm(np.diff(points, axis=0), axis=1) > max_gap) + 1
    return [p for p in np.split(points, cuts) if len(p) > 1]


def in_view(points, intrinsics, mount, max_range=3.0):
    """Which floor-frame points project inside the depth image and within its range.

    It does not tell whether something nearer hides them.
    """
    optical = (np.asarray(points) - mount.position) @ mount.rotation
    z = optical[:, 2]
    safe = np.where(z > 0, z, 1.0)
    u = intrinsics.fx * optical[:, 0] / safe + intrinsics.cx
    v = intrinsics.fy * optical[:, 1] / safe + intrinsics.cy
    return (z > 0.15) & (z < max_range) & (u >= 0) & (u <= intrinsics.width - 1) & \
        (v >= 0) & (v <= intrinsics.height - 1)


def floor_height(cloud, window=0.06):
    """Height of the floor in the cloud [m]: 0 when the camera height and tilt are right.

    Median of the points within ``window`` of z = 0 and closer than 1 m; None if there are few.
    """
    z = cloud[(np.abs(cloud[:, 2]) < window) & (np.hypot(cloud[:, 0], cloud[:, 1]) < 1.0), 2]
    return float(np.median(z)) if len(z) > 100 else None


def lidar_cloud_gap(lidar, cloud, band=0.015):
    """How far each LiDAR point is from the cloud, measured on the horizontal plane [m].

    Only the cloud points within ``band`` of the LiDAR height are compared, because that is
    the slice of the world the LiDAR sees.  Returns one distance per LiDAR point, nan where
    the cloud has nothing within 0.5 m.  Give it only LiDAR points that are ``in_view``:
    one just outside the image would be compared with the edge of the cloud.
    """
    out = np.full(len(lidar), np.nan)
    if len(lidar) == 0 or len(cloud) == 0:
        return out
    slab = cloud[np.abs(cloud[:, 2] - np.median(lidar[:, 2])) < band][:, :2]
    if len(slab) == 0:
        return out
    for i, p in enumerate(lidar[:, :2]):
        d = np.sqrt(((slab - p) ** 2).sum(1).min())
        if d < 0.5:
            out[i] = d
    return out


def colour_points(points, depth_mount, rotation, translation, image, colour_intrinsics):
    """Colour of each floor-frame point of the depth cloud, from the colour image.

    ``rotation`` (9 values) and ``translation`` are the message
    ``/d415/extrinsics/depth_to_color``: p_colour = R p_depth + t, with R stored by
    COLUMNS (librealsense convention).  Returns (N x 3 colours, mask of the points that
    fall inside the colour image); the others are grey.
    """
    R = np.asarray(rotation, dtype=float).reshape(3, 3, order="F")
    optical = (np.asarray(points) - depth_mount.position) @ depth_mount.rotation
    p = optical @ R.T + np.asarray(translation, dtype=float)
    k = colour_intrinsics
    z = np.where(p[:, 2] > 1e-6, p[:, 2], 1.0)
    u = np.rint(k.fx * p[:, 0] / z + k.cx).astype(int)
    v = np.rint(k.fy * p[:, 1] / z + k.cy).astype(int)
    ok = (p[:, 2] > 1e-6) & (u >= 0) & (u < image.shape[1]) & (v >= 0) & (v < image.shape[0])
    colours = np.full((len(p), 3), 128, dtype=np.uint8)
    colours[ok] = image[v[ok], u[ok]]
    return colours, ok


def to_start_frame(points, pose):
    """Floor-frame points of the robot at ``pose = (x, y, yaw)`` -> floor frame of the start pose."""
    x, y, yaw = pose
    c, s = np.cos(yaw), np.sin(yaw)
    out = np.array(points, dtype=float)
    out[:, 0] = x + c * points[:, 0] - s * points[:, 1]
    out[:, 1] = y + s * points[:, 0] + c * points[:, 1]
    return out


class VoxelMap:
    """Accumulated cloud: one point per cube of ``size`` metres.

    The colour camera sees a narrower angle than the depth camera: a cube keeps its colour
    when a later image sees it without one.
    A cube is shown once it was seen in ``min_frames`` images, which drops most isolated
    depth noise.  It does not remove people or things that moved: they leave a trail.
    """

    def __init__(self, size=0.025, min_frames=3):
        self.size, self.min_frames = size, min_frames
        self._cells = {}          # cube -> [images that saw it, last point, last colour, has colour]

    def add(self, points, colours, has_colour=None):
        """One image's points.  ``has_colour``: mask of the points whose colour is real
        (default: all of them)."""
        if len(points) == 0:
            return
        real = np.ones(len(points), dtype=bool) if has_colour is None else np.asarray(has_colour, dtype=bool)
        order = np.argsort(~real, kind="stable")          # in each cube, a point with colour first
        keys, first = np.unique(np.floor(points[order] / self.size).astype(np.int64), axis=0, return_index=True)
        for key, i in zip(map(tuple, keys.tolist()), order[first]):
            cell = self._cells.get(key)
            if cell is None:
                self._cells[key] = [1, points[i], colours[i], bool(real[i])]
            else:
                cell[0] += 1
                cell[1] = points[i]
                if real[i] or not cell[3]:
                    cell[2], cell[3] = colours[i], bool(real[i])

    def cloud(self):
        seen = [c for c in self._cells.values() if c[0] >= self.min_frames]
        if not seen:
            return np.zeros((0, 3)), np.zeros((0, 3), dtype=np.uint8)
        return np.array([c[1] for c in seen]), np.array([c[2] for c in seen])


def fit_floor(optical, tolerance=0.012, tries=300, seed=0):
    """Pose of the depth camera over the floor, measured from its own points.

    ``optical``: N x 3 points in the optical frame, mostly floor (lower part of the image,
    close range).  RANSAC finds the largest roughly horizontal plane.  Returns
    (camera height [m], pitch up [rad], roll [rad], share of the points on the plane), or None.
    It assumes that plane IS the floor and that the floor is level with the robot.
    """
    pts = np.asarray(optical, dtype=float)
    if len(pts) < 100:
        return None
    rng = np.random.default_rng(seed)
    best = None
    for _ in range(tries):
        a, b, c = pts[rng.choice(len(pts), 3, replace=False)]
        n = np.cross(b - a, c - a)
        length = np.linalg.norm(n)
        if length < 1e-9:
            continue
        n = n / length
        if abs(n[1]) < 0.85:                       # optical y points down: floor normal is close to it
            continue
        inliers = np.abs((pts - a) @ n) < tolerance
        if best is None or inliers.sum() > best.sum():
            best = inliers
    if best is None or best.sum() < 100:
        return None
    centre = pts[best].mean(0)
    up = np.linalg.svd(pts[best] - centre, full_matrices=False)[2][2]
    if up[1] > 0:
        up = -up
    return (float(abs(centre @ up)), float(np.arcsin(up[2])), float(np.arcsin(up[0])), float(best.mean()))
