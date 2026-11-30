"""AprilTag detection (family tag36h11): the person's signs and the corner tags.

Printed tags (docs/tags/apriltags_todos_A4.pdf): IDs 0 and 4 on the back of the person's
calves (8 cm, seen by the front D415 while following), IDs 1 and 5 on the chest (12 cm,
seen by the rear C270 while guiding), and two tags of 15 cm per corner, one on each wall:
2 and 6 at the start corner, 3 and 7 at the far corner (seen by the front D415).  The
detector is AprilTag 3 through ``pupil-apriltags`` (Wang & Olson 2016; Krogius,
Haggenmiller & Olson 2019); the pose of each tag comes from its four corners and the
size of its black square, which may differ from one ID to another.
"""

import atexit
from dataclasses import dataclass

import numpy as np

from .camera import Intrinsics, Mount

# pupil-apriltags can crash (segfault in quick_decode_uninit) when a Detector is destroyed
# while another one uses the same tag family.  Each configuration is therefore created
# once per process and shared; it is never destroyed before the process ends.  A shared
# detector must be used from one thread at a time (the ROS node's default executor does that).
_DETECTORS = {}


def _shared_detector(family, threads, decimate):
    key = (family, threads, decimate)
    if key not in _DETECTORS:
        from pupil_apriltags import Detector     # imported here so the rest of the package works without it
        detector = Detector(families=family, nthreads=threads, quad_decimate=decimate)
        # pupil-apriltags 1.0.4 destroys the family before the detector at shutdown.
        # Detach it while both C objects are alive, so its decode table is freed once.
        clear = detector.libc.apriltag_detector_clear_families
        clear.restype = None
        atexit.register(clear, detector.tag_detector_ptr)
        _DETECTORS[key] = detector
    return _DETECTORS[key]


@dataclass
class TagObservation:
    tag_id: int
    camera: str            # name of the camera that saw it ("front" or "rear")
    x: float               # tag centre in the robot frame [m]
    y: float
    z: float
    margin: float          # decision margin from the detector: higher is more reliable

    @property
    def distance(self):
        """Horizontal distance from the robot centre [m]."""
        return float(np.hypot(self.x, self.y))

    @property
    def bearing(self):
        """Angle from the robot's forward axis, positive to the left [rad]."""
        return float(np.arctan2(self.y, self.x))


class TagDetector:
    """Detects tags in a grey image and returns their position in the robot frame.

    Parameters
    ----------
    camera     : name copied into every observation.
    intrinsics : camera intrinsics (calibrate the real cameras; the simulation uses its own).
    mount      : pose of the camera on the robot.
    tag_size   : side of the black square [m] (not the white margin): one value for every tag,
                 or {tag_id: size} (``default_size`` for an ID that is not in it).
    ids        : tag IDs to keep; detections of other IDs are dropped.
    min_margin : detections below this decision margin are dropped as unreliable.
    """

    def __init__(self, camera, intrinsics: Intrinsics, mount: Mount, tag_size=0.21, ids=(0, 1, 2, 3, 4, 5, 6, 7),
                 min_margin=20.0, family="tag36h11", decimate=1.0, threads=2, default_size=0.21):
        self.camera = camera
        self.intrinsics = intrinsics
        self.mount = mount
        self.tag_size = tag_size
        self.default_size = default_size
        self.ids = set(ids)
        self.min_margin = min_margin
        self._detector = _shared_detector(family, threads, decimate)

    def detect(self, gray):
        """``gray``: H x W uint8 image.  Returns a list of TagObservation."""
        gray = np.ascontiguousarray(gray, dtype=np.uint8)
        # The pose is computed for a 1 m tag and scaled: the position of a planar tag seen in the
        # same image grows linearly with its real size (the rotation does not change).
        found = self._detector.detect(gray, estimate_tag_pose=True,
                                      camera_params=self.intrinsics.params, tag_size=1.0)
        out = []
        for d in found:
            if d.tag_id not in self.ids or d.decision_margin < self.min_margin:
                continue
            p = self.mount.to_robot(np.asarray(d.pose_t).ravel() * self.size_of(d.tag_id))
            out.append(TagObservation(int(d.tag_id), self.camera, float(p[0]), float(p[1]), float(p[2]),
                                      float(d.decision_margin)))
        return out

    def size_of(self, tag_id):
        if isinstance(self.tag_size, dict):
            return float(self.tag_size.get(tag_id, self.default_size))
        return float(self.tag_size)


def combine(tags, ids, camera=None):
    """One observation of the person from all their tags seen in one image (e.g. both calves):
    the mean position of the tags whose ID is in ``ids`` (and seen by ``camera``), or None."""
    mine = [t for t in tags if t.tag_id in ids and (camera is None or t.camera == camera)]
    if not mine:
        return None
    if len(mine) == 1:
        return mine[0]
    best = max(mine, key=lambda t: t.margin)
    return TagObservation(best.tag_id, best.camera, float(np.mean([t.x for t in mine])),
                          float(np.mean([t.y for t in mine])), float(np.mean([t.z for t in mine])),
                          float(best.margin))
