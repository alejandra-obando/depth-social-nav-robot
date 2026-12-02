"""AprilTag detection by role, robust to lighting changes (docs/architecture_v2.md §8).

Strategy against lighting, from cheap to expensive:
  1. In the camera (cam_streamer): automatic exposure without lowering fps, backlight and 60 Hz anti-flicker.
  2. Pre-processing cascade on the PC, only while the wanted role is missing:
       raw  -> CLAHE (local contrast: shadows, backlight, partial reflections)
            -> automatic gamma (global image very dark or very bright).
     Raw is the normal case and costs nothing extra; the other variants are only paid for
     when the tag does not show up.
  3. Detection filter: hamming == 0 and decision_margin >= threshold (from the calibration).
  4. If several tags of the same role are seen, `detect` returns the one with the highest
     decision_margin and `cascade` returns all of them (the person wears one on each leg).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np
import yaml
from pupil_apriltags import Detector

HERE = Path(__file__).resolve().parent
CAMERAS = {"d415": 0, "c270": 1}
# Nominal intrinsics if the HELLO arrives without them (the calibration corrects the scale).
FX_NOMINAL = {0: 615.0, 1: 680.0}

VARIANTS = ("raw", "clahe", "gamma")


@dataclass(frozen=True)
class Role:
    name: str
    ids: tuple[int, ...]
    size: float
    camera: int


@dataclass
class Detection:
    role: str
    tag_id: int
    margin: float
    distance: float   # [m] tag centre to camera (norm of t)
    x: float          # [m] lateral in the camera frame (+ right)
    z: float          # [m] depth in the camera frame
    side_px: float    # mean side of the tag in pixels
    corners: np.ndarray
    variant: str


@dataclass
class Intrinsics:
    fx: float
    fy: float
    cx: float
    cy: float

    @classmethod
    def from_hello(cls, hello: dict | None, cam: int, w: int = 640, h: int = 480) -> "Intrinsics":
        for c in (hello or {}).get("cams", []):
            if c.get("id") == cam and c.get("fx"):
                return cls(c["fx"], c["fy"], c["cx"], c["cy"])
        f = FX_NOMINAL[cam] * w / 640
        return cls(f, f, (w - 1) / 2, (h - 1) / 2)


def load_roles(path: str | Path = HERE / "tags.yaml") -> dict[str, Role]:
    data = yaml.safe_load(Path(path).read_text())
    roles, seen = {}, {}
    for name, r in data["roles"].items():
        for i in r["ids"]:
            if i in seen:
                raise ValueError(f"tag {i} is in two roles: {seen[i]} and {name}")
            seen[i] = name
        roles[name] = Role(name, tuple(r["ids"]), float(r["size"]), CAMERAS[r["camera"]])
    return roles


_CLAHE = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))


def preprocess(img: np.ndarray, variant: str) -> np.ndarray:
    if variant == "raw":
        return img
    if variant == "clahe":
        return _CLAHE.apply(img)
    if variant == "gamma":
        # Moves the median brightness towards 0.5: dark -> gamma < 1 brightens; bright -> gamma > 1.
        # Median from the histogram: same as np.median and ~6 times faster.
        h = np.cumsum(cv2.calcHist([img], [0], None, [256], [0, 256]).ravel())
        med = float(np.searchsorted(h, (img.size - 1) // 2 + 1) + np.searchsorted(h, img.size // 2 + 1)) / 2 / 255.0
        med = min(max(med, 0.02), 0.98)
        g = np.log(0.5) / np.log(med)
        lut = (np.clip((np.arange(256) / 255.0) ** g, 0, 1) * 255).astype(np.uint8)
        return cv2.LUT(img, lut)
    raise ValueError(variant)


class _Detector(Detector):
    def __del__(self):
        """The pupil_apriltags destructor frees the families before the detector and crashes with several
        threads (segfault). There is one detector per process: the OS frees it."""


@dataclass
class TagDetector:
    roles: dict[str, Role] = field(default_factory=load_roles)
    min_margin: float = 20.0
    decimate: float = 1.0
    threads: int = 2

    def __post_init__(self):
        self._det = _Detector(families="tag36h11", nthreads=self.threads, quad_decimate=self.decimate,
                              refine_edges=True, decode_sharpening=0.25)
        self._role_of_id = {i: r for r in self.roles.values() for i in r.ids}

    def detect_variant(self, img: np.ndarray, intr: Intrinsics, variant: str,
                       min_margin: float | None = None) -> list[Detection]:
        """All valid detections of one variant (without choosing per role)."""
        mm = self.min_margin if min_margin is None else min_margin
        out = []
        # Pose with tag_size = 1 and then scaled by the role size (t is linear in the size).
        dets = self._det.detect(preprocess(img, variant), estimate_tag_pose=True,
                                camera_params=(intr.fx, intr.fy, intr.cx, intr.cy), tag_size=1.0)
        for d in dets:
            role = self._role_of_id.get(d.tag_id)
            if role is None or d.hamming != 0 or d.decision_margin < mm:
                continue
            out.append(self._pose(d, role, variant))
        return out

    def cascade(self, img: np.ndarray, intr: Intrinsics, role: str | None = None) -> list[Detection]:
        """Detections (one per ID, highest margin first) of the variants raw -> CLAHE -> gamma,
        stopping at the first one where `role` appears (None: any tag). Includes the other roles
        seen in the variants tried."""
        by_id: dict[int, Detection] = {}
        for v in VARIANTS:
            for d in self.detect_variant(img, intr, v):
                if d.tag_id not in by_id or d.margin > by_id[d.tag_id].margin:
                    by_id[d.tag_id] = d
            if any(role in (None, d.role) for d in by_id.values()):
                break
        return sorted(by_id.values(), key=lambda d: -d.margin)

    def detect(self, img: np.ndarray, intr: Intrinsics) -> dict[str, Detection]:
        """The best detection (highest margin) of each role seen."""
        best: dict[str, Detection] = {}
        for d in self.cascade(img, intr):
            best.setdefault(d.role, d)
        return best

    @staticmethod
    def _pose(d, role: Role, variant: str) -> Detection:
        t = np.asarray(d.pose_t, float).ravel() * role.size
        c = d.corners
        side = float(np.mean([np.linalg.norm(c[i] - c[(i + 1) % 4]) for i in range(4)]))
        return Detection(role.name, d.tag_id, float(d.decision_margin), float(np.linalg.norm(t)),
                         float(t[0]), float(t[2]), side, c, variant)
