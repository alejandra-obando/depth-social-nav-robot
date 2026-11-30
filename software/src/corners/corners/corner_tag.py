"""A room corner recognised by the AprilTags on its two walls.

Each exam corner carries two tag36h11 tags (start corner IDs 2 and 6, far corner IDs 3
and 7), one on each wall, ``offset`` metres from the corner along the wall, facing the
room.  Every time the front camera sees one of them, the corner position is put in the
odometry frame and averaged, so it keeps being known when the tags later leave the
camera view (too close, or hidden by the person).

Where the corner is from a tag: the odometry frame is the start frame (x from the start
corner towards the far corner, along the room diagonal), so the walls of a square room
run at 45 degrees to x and their directions are known without measuring the tag's own
orientation (noisy for a small tag far away).  In a rectangular room the walls are a few
degrees off 45: with offset 0.30 m and a 6 x 8 m room the corner moves ~4 cm.

This complements the LiDAR corner detector (``corner_detector.py``): the corners of the
exam room may be cluttered, and a unique ID cannot be confused with another corner or
an obstacle.
"""

import numpy as np


def wall_offsets(left_id, right_id, view, offset):
    """{tag_id: corner - tag} in the odometry frame, for a corner seen along ``view``.

    ``view``     : direction from the room into the corner (odometry frame), e.g. (1, 0)
                   for the far corner and (-1, 0) for the start corner.
    ``left_id``  : tag on the wall to the LEFT when you look into the corner from the room.
    ``right_id`` : tag on the wall to the right.
    ``offset``   : from the corner to the centre of each tag, along its wall [m].
    """
    u = np.asarray(view, float) / np.linalg.norm(view)
    left = np.array([-u[1], u[0]])
    out = {}
    for tag_id, side in ((left_id, 1.0), (right_id, -1.0)):
        if tag_id is None or tag_id < 0:
            continue
        wall = (-u + side * left) / np.sqrt(2)          # from the corner along this wall, into the room
        out[int(tag_id)] = -offset * wall
    return out


class CornerTag:
    """Parameters
    ----------
    offsets   : {tag_id: (dx, dy)} added to the tag position (odometry frame) to get the
                corner; see ``wall_offsets``.
    n_confirm : detections needed before the corner counts as recognised.
    gain      : weight of a new detection in the running average of the corner position.
    """

    def __init__(self, offsets, n_confirm=3, gain=0.3):
        self.offsets = {int(k): np.asarray(v, float) for k, v in offsets.items()}
        self.n_confirm = n_confirm
        self.gain = gain
        self.count = 0
        self.corner = None        # corner position in the odometry frame

    @property
    def confirmed(self):
        return self.count >= self.n_confirm

    def update(self, pose, tag):
        """Process one TagObservation (robot frame) taken at odometry ``pose``."""
        if tag.tag_id not in self.offsets:
            return
        px, py, yaw = pose
        c, s = np.cos(yaw), np.sin(yaw)
        new = np.array([px + c * tag.x - s * tag.y, py + s * tag.x + c * tag.y]) + self.offsets[tag.tag_id]
        self.corner = new if self.corner is None else self.corner + self.gain * (new - self.corner)
        self.count += 1

    def distance(self, pose):
        """Distance from the robot centre to the corner [m] (inf while unknown)."""
        if self.corner is None:
            return np.inf
        return float(np.hypot(self.corner[0] - pose[0], self.corner[1] - pose[1]))
