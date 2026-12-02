"""Second delivery: one simulated D415 depth image as a cloud, with the LD19 line on it.

    python -m visualization.sim_frame                 # opens Rerun
    python -m visualization.sim_frame --save          # writes visualization/results/sim_frame.rrd
    python -m visualization.sim_frame --png           # also writes a top and side view (sim_frame.png)

The scene is a corner of the simulated room, chosen so that every kind of object is in
view: walls and a briefcase (both sensors), a 10 cm tablet stack (only the depth
camera) and the person's legs.  The camera poses are read from social_nav.yaml, as
with a real recording.
"""

import argparse
import os
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")      # off-screen rendering without a display

import mujoco       # noqa: E402
import numpy as np  # noqa: E402

from simulation import world as W                                   # noqa: E402
from simulation.cameras import RenderedDepth, mount_from_model      # noqa: E402
from simulation.people import set_mocap                             # noqa: E402
from simulation.sensors import Lidar                                # noqa: E402

from .cloud import (depth_to_cloud, floor_height, in_view, lidar_cloud_gap, lidar_to_cloud,    # noqa: E402
                    load_mounts)

RESULTS = Path(__file__).resolve().parent / "results"
ROBOT_XY, ROBOT_YAW = np.array([5.3, 5.3]), np.radians(45)      # facing the far corner
# In the robot frame (forward, left) [m].
STACK, BRIEFCASE, PERSON = (0.85, -0.25), (1.5, -0.75), (1.35, 0.35)


def _to_world(forward, left):
    c, s = np.cos(ROBOT_YAW), np.sin(ROBOT_YAW)
    return ROBOT_XY + np.array([c * forward - s * left, s * forward + c * left])


def capture(seed=0, width=424, height=240):
    """(depth image [m], depth intrinsics, LiDAR (angles, ranges), model, data).

    424 x 240 is the depth profile the real D415 is started with (social_nav.launch.py).
    """
    layout = W.Layout(stacks=[tuple(_to_world(*STACK))],
                      briefcases=[tuple(_to_world(*BRIEFCASE)) + (ROBOT_YAW + 0.6,)])
    _, model = W.build(layout, tags=True)
    data = mujoco.MjData(model)
    data.qpos[0:3] = [ROBOT_XY[0], ROBOT_XY[1], 0.03]
    data.qpos[3:7] = W.robot_quat(ROBOT_YAW)
    set_mocap(model, data, "guide", _to_world(*PERSON), ROBOT_YAW)      # back turned to the robot
    mujoco.mj_forward(model, data)
    for _ in range(int(1.0 / model.opt.timestep)):                       # let the robot settle
        mujoco.mj_step(model, data)
    camera = RenderedDepth(model, width=width, height=height, seed=seed)
    return (camera.depth(data), camera.intrinsics, Lidar(model, seed=seed).read(model, data), model, data)


def report(cloud, lidar, intrinsics, mount):
    gap = lidar_cloud_gap(lidar[in_view(lidar, intrinsics, mount)], cloud)
    both = gap[np.isfinite(gap)]
    print(f"cloud: {len(cloud)} points | LiDAR: {len(lidar)} points, {len(both)} inside the depth image and compared")
    if len(both):
        print(f"LiDAR to cloud at the scan height: median {100 * np.median(both):.1f} cm, "
              f"90 % within {100 * np.percentile(both, 90):.1f} cm, "
              f"{100 * np.mean(both < 0.05):.0f} % within 5 cm")
    floor = floor_height(cloud)
    if floor is not None:
        print(f"floor in the cloud: z = {100 * floor:+.1f} cm (should be 0)")
    return both


def save_png(path, cloud, lidar):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, (top, side) = plt.subplots(1, 2, figsize=(14, 6.5), gridspec_kw={"width_ratios": [1.2, 1]})
    # Drawn from the lowest point up, so the floor does not hide the objects.
    c = cloud[np.argsort(cloud[:, 2])]
    shown = top.scatter(-c[:, 1], c[:, 0], c=np.clip(c[:, 2], 0, 0.6), s=1, cmap="viridis", vmin=0, vmax=0.6)
    near = lidar[(lidar[:, 0] > -0.4) & (lidar[:, 0] < 3.2) & (np.abs(lidar[:, 1]) < 2)]
    top.scatter(-near[:, 1], near[:, 0], c="#ff8c00", s=9, label="LiDAR LD19")
    top.plot(0, 0, "k^", ms=10, label="robot")
    top.set(title="Top view", xlabel="right of the robot [m]", ylabel="ahead [m]", aspect="equal",
            xlim=(-2, 2), ylim=(-0.3, 3.2))
    top.legend(loc="lower left")
    fig.colorbar(shown, ax=top, label="height above the floor [m]")
    side.scatter(c[:, 0], c[:, 2], s=1, c="#33688e", label="D415 cloud")
    front = near[near[:, 0] > 0]
    side.scatter(front[:, 0], front[:, 2], c="#ff8c00", s=9, label="LiDAR (z = 16.3 cm)")
    side.axhline(0.10, color="#a0663a", lw=1, ls="--", label="10 cm")
    side.set(title="Side view", xlabel="ahead [m]", ylabel="height [m]", xlim=(0, 3.2), ylim=(-0.05, 0.65))
    side.legend(loc="upper left")
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--save", action="store_true", help="write a .rrd file instead of opening the viewer")
    ap.add_argument("--png", action="store_true", help="also write sim_frame.png")
    ap.add_argument("--no-view", action="store_true", help="only print the check (and the PNG)")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()

    depth, intrinsics, scan, model, data = capture(a.seed)
    mount = load_mounts()["depth_camera"]
    cloud = depth_to_cloud(depth, intrinsics, mount)
    lidar = lidar_to_cloud(*scan)
    report(cloud, lidar, intrinsics, mount)
    # In the simulation the true camera pose is known: how far is the one in the YAML?
    true = mount_from_model(model, data, "d415_depth")
    angle = np.arccos(np.clip((np.trace(true.rotation.T @ mount.rotation) - 1) / 2, -1, 1))
    print(f"camera pose, social_nav.yaml vs the simulated robot: "
          f"{100 * np.linalg.norm(true.position - mount.position):.1f} cm, {np.degrees(angle):.1f} deg")

    if a.png:
        save_png(RESULTS / "sim_frame.png", cloud, lidar)
        print(f"wrote {RESULTS / 'sim_frame.png'}")
    if not a.no_view:
        from . import rerun_view
        target = RESULTS / "sim_frame.rrd" if a.save else None
        rerun_view.start(save=target)
        rerun_view.log_frame(cloud, lidar, depth)
        print(f"wrote {target}" if target else "sent to the Rerun viewer")


if __name__ == "__main__":
    main()
