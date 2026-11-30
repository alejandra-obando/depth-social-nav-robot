"""Draws the cloud, the LiDAR line and the robot in Rerun."""

import sys
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as rrb

from .cloud import split_line, to_start_frame

ORANGE = [255, 140, 0]
# Robot outline on the floor, from software/config/footprint_no_gripper.yaml.
FOOTPRINT = [(0.163, 0.049), (0.038, 0.153), (-0.036, 0.153), (-0.127, 0.081), (-0.161, 0.037),
             (-0.164, -0.024), (-0.127, -0.081), (-0.037, -0.153), (0.038, -0.153), (0.163, -0.049)]


def height_colours(z, low=0.0, high=0.6):
    """Blue (floor) -> green -> yellow (``high`` and above).  Used until the cloud has image colour."""
    stops = np.array([[60, 70, 130], [40, 150, 190], [80, 200, 110], [240, 230, 90]], dtype=float)
    t = np.clip((np.asarray(z) - low) / (high - low), 0, 1) * (len(stops) - 1)
    return np.stack([np.interp(t, np.arange(len(stops)), stops[:, c]) for c in range(3)], 1).astype(np.uint8)


def start(save=None, replay=False, grey=False):
    """Open the Rerun viewer, or write a .rrd file to open later (``save``).

    ``replay``: layout for a recording, with the colour image and the robot moving.
    """
    rr.init("depth-social-nav-map")
    images = [rrb.Spatial2DView(origin="depth", name="Profundidad D415")]
    if replay:
        images.insert(0, rrb.Spatial2DView(origin="colour",
                                           name="Blanco y negro D415" if grey else "Color D415"))
    layout = rrb.Blueprint(
        rrb.Horizontal(rrb.Spatial3DView(origin="world", name="Mapa 3D"), rrb.Vertical(*images),
                       column_shares=[3, 1]),
        collapse_panels=True)
    if save:
        Path(save).parent.mkdir(parents=True, exist_ok=True)
        rr.save(str(save), default_blueprint=layout)
    else:
        # The viewer that comes with rerun-sdk sits next to this Python, so the venv
        # does not need to be activated.
        viewer = Path(sys.executable).parent / "rerun"
        rr.spawn(executable_path=str(viewer) if viewer.is_file() else None)
        rr.send_blueprint(layout)
    rr.log("world", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
    outline = [(x, y, 0.005) for x, y in FOOTPRINT + FOOTPRINT[:1]]
    rr.log("world/robot/outline", rr.LineStrips3D([outline], colors=[[255, 255, 255]], radii=0.005), static=True)
    rr.log("world/robot/forward", rr.Arrows3D(origins=[[0, 0, 0.005]], vectors=[[0.3, 0, 0]],
                                              colors=[[255, 255, 255]]), static=True)


def log_frame(cloud, lidar, depth):
    rr.log("world/cloud", rr.Points3D(cloud, colors=height_colours(cloud[:, 2]), radii=0.006))
    rr.log("world/lidar/points", rr.Points3D(lidar, colors=[ORANGE], radii=0.012))
    rr.log("world/lidar/line", rr.LineStrips3D(split_line(lidar), colors=[ORANGE], radii=0.006))
    rr.log("depth", rr.DepthImage(np.nan_to_num(depth, posinf=0.0).astype(np.float32), meter=1.0))


def log_replay(n, frame, cloud, colours, lidar, path, world, final=False, detail=False):
    """One depth image of a recording, on the timeline "tiempo".

    ``world/map`` is the accumulated map (refreshed once a second), ``world/robot`` moves
    with the odometry and holds what the sensors see at this instant.
    """
    rr.set_time("tiempo", duration=float(frame.t))
    if frame.pose is not None:
        x, y, yaw = frame.pose
        rr.log("world/robot", rr.Transform3D(translation=[x, y, 0.0],
                                             rotation=rr.RotationAxisAngle([0, 0, 1], radians=float(yaw))))
    # In the detailed map the cloud of the instant is thinned: it only repeats the map.
    every = 4 if detail else 1
    rr.log("world/robot/cloud", rr.Points3D(cloud[::every], colors=colours[::every],
                                            radii=0.003 if detail else 0.006))
    if lidar is None:
        rr.log("world/robot/lidar", rr.Clear(recursive=True))
    else:
        rr.log("world/robot/lidar/points", rr.Points3D(lidar, colors=[ORANGE], radii=0.012))
        rr.log("world/robot/lidar/line", rr.LineStrips3D(split_line(lidar), colors=[ORANGE], radii=0.006))
    if len(path) > 1:
        rr.log("world/trajectory", rr.LineStrips3D([path], colors=[[255, 40, 40]], radii=0.01))
    if n % (18 if detail else 6) == 0 or final:      # the detailed map is big: refreshed less often
        points, point_colours = world.cloud()
        rr.log("world/map", rr.Points3D(points, colors=point_colours, radii=0.006 if detail else 0.01))
    rr.log("depth", rr.DepthImage(frame.depth, meter=1.0))
    if frame.colour is not None and n % 2 == 0:
        rr.log("colour", rr.Image(frame.colour).compress(jpeg_quality=75))
