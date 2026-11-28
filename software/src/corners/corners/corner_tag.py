"""A room corner recognised by the AprilTag stuck in it.

Each exam corner carries its own tag36h11 (ID 2 start corner, ID 3 far corner) on a
board across the corner, facing the diagonal, its centre ``inset`` metres in front of
the corner itself.  Every time the front camera sees the tag, the corner position is
put in the odometry frame and averaged, so it keeps being known when the tag later
leaves the camera view (too close, or hidden by the person).

This complements the LiDAR corner detector (``corner_detector.py``): the corners of
the exam room may be cluttered, and a unique ID cannot be confused with another
corner or an obstacle.
"""

import numpy as np


class CornerTag:
    """Parameters
    ----------
    tag_id    : tag36h11 ID of the corner.
    inset     : distance from the corner to the centre of the tag [m] (a board of width w
                across a 90 deg corner has its centre w/2 in front of it).
    n_confirm : detections needed before the corner counts as recognised.
    gain      : weight of a new detection in the running average of the corner position.
    """

    def __init__(self, tag_id, inset=0.13, n_confirm=3, gain=0.3):
        self.tag_id = tag_id
        self.inset = inset
        self.n_confirm = n_confirm
        self.gain = gain
        self.count = 0
        self.corner = None        # corner position in the odometry frame

    @property
    def confirmed(self):
        return self.count >= self.n_confirm

    def update(self, pose, tag):
        """Process one TagObservation (robot frame) taken at odometry ``pose``."""
        if tag.tag_id != self.tag_id:
            return
        d = np.hypot(tag.x, tag.y)
        # The corner is behind the tag, along the line of sight (the robot roughly faces it).
        k = (d + self.inset) / max(d, 1e-6)
        px, py, yaw = pose
        c, s = np.cos(yaw), np.sin(yaw)
        x, y = tag.x * k, tag.y * k
        new = np.array([px + c * x - s * y, py + s * x + c * y])
        self.corner = new if self.corner is None else self.corner + self.gain * (new - self.corner)
        self.count += 1

    def distance(self, pose):
        """Distance from the robot centre to the corner [m] (inf while unknown)."""
        if self.corner is None:
            return np.inf
        return float(np.hypot(self.corner[0] - pose[0], self.corner[1] - pose[1]))
