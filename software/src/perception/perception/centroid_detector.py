"""The simplest tag detector: centroid of the largest dark square blob.

Used only to compare against AprilTag 3 (``compare_detectors``); the robot uses
``apriltag_detector``.

1. Grey image -> blur -> Otsu threshold (dark pixels = 1).
2. Outer contours of the dark regions; keep those that look like a solid square:
   side >= ``min_side_px``, aspect ratio of the rotated bounding box <= ``max_aspect``,
   and contour area >= ``min_fill`` x box area.  The white cells inside a tag do not
   matter: only the outer contour is used.
3. The largest one is the tag.  Its centroid (image moments) gives the bearing, and its
   apparent side (mean of the box sides) with the known tag size gives the distance:
   z = fx * tag_size / side_px.

It gives no ID, so any dark square (a black backpack, a screen, a shadow) can be taken
for the tag, and it cannot tell the back tag from the chest tag or a corner tag.
"""

from dataclasses import dataclass

import cv2
import numpy as np

from .camera import Intrinsics


@dataclass
class CentroidObservation:
    cx: float              # centroid [px]
    cy: float
    side_px: float         # apparent side of the square [px]
    distance: float        # horizontal distance from the lens [m]
    bearing: float         # angle from the optical axis, positive to the left [rad]
    candidates: int        # dark squares that passed the shape test (1 = unambiguous)
    box: np.ndarray        # 4 x 2 corners of the rotated box [px], for drawing


class CentroidDetector:
    def __init__(self, intrinsics: Intrinsics, tag_size=0.21, min_side_px=12, max_aspect=1.4, min_fill=0.8):
        self.intrinsics = intrinsics
        self.tag_size = tag_size
        self.min_side_px = min_side_px
        self.max_aspect = max_aspect
        self.min_fill = min_fill

    def squares(self, gray):
        """All dark blobs that pass the shape test: list of (contour area, rotated box)."""
        g = cv2.GaussianBlur(np.ascontiguousarray(gray, dtype=np.uint8), (5, 5), 0)
        _, dark = cv2.threshold(g, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
        contours, _ = cv2.findContours(dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        out = []
        for c in contours:
            area = cv2.contourArea(c)
            if area < self.min_side_px ** 2:
                continue
            rect = cv2.minAreaRect(c)
            w, h = rect[1]
            if min(w, h) < self.min_side_px or max(w, h) / max(min(w, h), 1e-6) > self.max_aspect:
                continue
            if area < self.min_fill * w * h:
                continue
            out.append((area, rect, c))
        return out

    def detect(self, gray):
        """Returns the CentroidObservation of the largest dark square, or None."""
        sq = self.squares(gray)
        if not sq:
            return None
        area, rect, c = max(sq, key=lambda s: s[0])
        m = cv2.moments(c)
        cx, cy = m["m10"] / m["m00"], m["m01"] / m["m00"]
        side = 0.5 * (rect[1][0] + rect[1][1])
        k = self.intrinsics
        z = k.fx * self.tag_size / side                     # along the optical axis
        x = (cx - k.cx) / k.fx * z                          # to the right
        return CentroidObservation(cx, cy, side, float(np.hypot(z, x)), float(np.arctan2(-x, z)),
                                   len(sq), cv2.boxPoints(rect))
