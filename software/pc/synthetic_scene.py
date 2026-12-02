"""Draws the person's tag as the D415 would see it, to test without a robot or camera."""
from __future__ import annotations

import time

import cv2
import numpy as np

from detection import load_roles
from estimation import CameraMount, to_robot
from streamer_simulator import HELLO

WIDTH, HEIGHT, F, CX, CY = (HELLO["cams"][0][k] for k in ("w", "h", "fx", "cx", "cy"))
SIZE = load_roles()["person_back"].size
BACKGROUND = 150


def tag_image(tag_id: int = 0, cell: int = 16) -> np.ndarray:
    """Tag36h11 (8x8 cells) with a white margin of one cell."""
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    img = cv2.aruco.generateImageMarker(d, tag_id, 8 * cell)
    return cv2.copyMakeBorder(img, cell, cell, cell, cell, cv2.BORDER_CONSTANT, value=255)


def draw(person, pose=(0.0, 0.0, 0.0), others=()) -> np.ndarray:
    """Grey image with the tag at `person` (x, y in odom; None = not visible), facing the camera and
    at its height, seen from the robot at `pose`. `others`: more tags as [(id, size, (x, y))]."""
    img = np.full((HEIGHT, WIDTH), BACKGROUND, np.uint8)
    tags = [(0, SIZE, person)] if person is not None else []
    for tag_id, size, point in [*tags, *others]:
        _paste(img, tag_id, size, *CameraMount().to_camera(to_robot(pose, point)))
    return img


def _paste(img, tag_id: int, size: float, x: float, z: float) -> None:
    if z < 0.25:
        return
    tag = tag_image(tag_id)
    h = size * 10 / 8 / 2                                    # half side including the margin
    k = 2                                                    # drawn at double size and reduced
    dest = np.float32([[(F * (x + sx * h) / z + CX) * k, (F * (sy * h) / z + CY) * k]
                       for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
    n = tag.shape[0]
    src = np.float32([[0, 0], [n, 0], [n, n], [0, n]])
    big = cv2.resize(img, (WIDTH * k, HEIGHT * k), interpolation=cv2.INTER_NEAREST)
    cv2.warpPerspective(tag, cv2.getPerspectiveTransform(src - 0.5, dest - 0.5), (WIDTH * k, HEIGHT * k),
                        dst=big, flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_TRANSPARENT)
    img[:] = cv2.resize(big, (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA)


def script(period: float = 20.0):
    """Demo person (robot start frame): enters at 1.1 m, moves and hides."""
    t0 = time.monotonic()

    def scene():
        t = (time.monotonic() - t0) % period
        if t < 2.0 or 12.0 <= t < 16.0:                      # no person / long occlusion
            return draw(None)
        return draw((1.15 + 0.25 * np.sin(t / 2), 0.25 * np.sin(t / 3)))

    return scene
