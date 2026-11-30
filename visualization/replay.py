"""Builds the 3-D map of a recording: coloured D415 cloud, LD19 line, trajectory and accumulated map.

    python -m visualization.replay ../muestra_mapa_01                 # opens Rerun
    python -m visualization.replay ../muestra_mapa_01 --save --png    # files in visualization/results/
    python -m visualization.replay ../muestra_mapa_01 --save --png --no-view   # only the PNG and the checks

This works on a recording, after the run.  It is not a live view.
"""

import argparse
from pathlib import Path

import numpy as np

from .bag import Recording
from .cloud import (Mount, VoxelMap, colour_points, depth_to_cloud, fit_floor, in_view, lidar_cloud_gap,
                    lidar_to_cloud, load_mounts, to_start_frame)

RESULTS = Path(__file__).resolve().parent / "results"


def floor_points(frame, intrinsics, every=4):
    """Optical-frame points of the lower part of the image closer than 2 m."""
    z = frame.depth[::every, ::every]
    v, u = np.mgrid[0:frame.depth.shape[0]:every, 0:frame.depth.shape[1]:every]
    ok = (z > 0.15) & (z < 2.0) & (v > intrinsics.cy + 0.15 * intrinsics.height)
    z, u, v = z[ok], u[ok], v[ok]
    return np.stack([(u - intrinsics.cx) / intrinsics.fx * z, (v - intrinsics.cy) / intrinsics.fy * z, z], 1)


def fitted_mount(rec, mount):
    """The YAML camera pose with its height and tilt replaced by those fitted to the floor.

    Only for the map on the laptop, to see what the measurement changes.  The YAML is not
    touched: the camera is measured on the robot.
    """
    fits = [fit_floor(floor_points(f, rec.depth_intrinsics)) for n, f in enumerate(rec.frames()) if n % 6 == 0]
    fits = [f for f in fits if f is not None]
    if not fits:
        raise SystemExit("the floor was not found: the camera pose cannot be fitted")
    height, pitch = np.median(np.array(fits)[:, :2], axis=0)
    return Mount.from_angles(mount.position[0], mount.position[1], height, 0.0, pitch)


def process(rec, mount, on_frame=None, voxel=0.025, stride=2, min_frames=3):
    """Runs through the recording.  Returns (accumulated map, trajectory, statistics)."""
    world = VoxelMap(voxel, min_frames)
    path, gaps, floors = [], [], []
    used = dict(images=0, colour=0, scan=0, pose=0)
    for n, f in enumerate(rec.frames()):
        cloud = depth_to_cloud(f.depth, rec.depth_intrinsics, mount, stride=stride)
        colours = np.full((len(cloud), 3), 128, dtype=np.uint8)
        coloured = False
        real = np.zeros(len(cloud), dtype=bool)          # which points have a real colour
        if f.colour is not None and rec.extrinsics is not None and rec.colour_intrinsics is not None:
            colours, real = colour_points(cloud, mount, *rec.extrinsics, f.colour, rec.colour_intrinsics)
            coloured = True
        lidar = None
        if f.scan is not None:
            lidar = lidar_to_cloud(*f.scan)
            if n % 6 == 0:                      # once a second is enough for the check
                full = depth_to_cloud(f.depth, rec.depth_intrinsics, mount)
                g = lidar_cloud_gap(lidar[in_view(lidar, rec.depth_intrinsics, mount)], full)
                gaps.append(g[np.isfinite(g)])
        if n % 6 == 0:
            fit = fit_floor(floor_points(f, rec.depth_intrinsics))
            if fit is not None:
                floors.append(fit)
        if f.pose is not None:                  # without a pose the image cannot be placed in the room
            world.add(to_start_frame(cloud, f.pose), colours, real)
            path.append((f.pose[0], f.pose[1], 0.01))
        used["images"] += 1
        used["colour"] += coloured
        used["scan"] += lidar is not None
        used["pose"] += f.pose is not None
        if on_frame is not None:
            on_frame(n, f, cloud, colours, lidar, path, world)
    stats = dict(used=used, gaps=np.concatenate(gaps) if gaps else np.zeros(0),
                 floor=np.array(floors) if floors else None)
    return world, np.array(path).reshape(-1, 3), stats


def report(rec, mount, world, path, stats):
    u = stats["used"]
    kind = "grey (infrared)" if rec.grey else "colour"
    print(f"depth images: {u['images']} | with {kind} {u['colour']}, LiDAR {u['scan']}, pose {u['pose']}")
    print(f"accumulated map: {len(world.cloud()[0])} points")
    if len(path):
        print(f"robot: farthest {100 * np.linalg.norm(path[:, :2] - path[0, :2], axis=1).max():.1f} cm "
              f"from the first pose")
    g = stats["gaps"]
    if len(g):
        print(f"LiDAR to cloud ({len(g)} points compared): median {100 * np.median(g):.1f} cm, "
              f"90 % within {100 * np.percentile(g, 90):.1f} cm, {100 * np.mean(g < 0.05):.0f} % within 5 cm")
    else:
        print("LiDAR to cloud: nothing to compare")
    if stats["floor"] is None:
        print("floor: not found")
        return
    height, pitch, roll, share = np.median(stats["floor"], axis=0)
    spread = np.ptp(stats["floor"][:, 0])
    forward = mount.rotation @ [0, 0, 1]
    print(f"depth camera over the floor, fitted: height {100 * height:.1f} cm (range {100 * spread:.1f} cm), "
          f"pitch up {np.degrees(pitch):.1f} deg, roll {np.degrees(roll):+.1f} deg, "
          f"{100 * share:.0f} % of the points on the plane")
    print(f"depth camera in social_nav.yaml:      height {100 * mount.position[2]:.1f} cm, "
          f"pitch up {np.degrees(np.arcsin(forward[2])):.1f} deg")


def save_png(path_png, world, path, lidar_all):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    pts, col = world.cloud()
    order = np.argsort(pts[:, 2])
    pts, col = pts[order], col[order] / 255.0
    fig, (top, side) = plt.subplots(1, 2, figsize=(15, 7), gridspec_kw={"width_ratios": [1, 1.1]})
    low = pts[:, 2] < 1.2                       # lamps and ceiling would cover the room
    top.scatter(-pts[low, 1], pts[low, 0], c=col[low], s=1.5)
    if lidar_all is not None:
        near = lidar_all[np.hypot(lidar_all[:, 0], lidar_all[:, 1]) < 4]
        top.scatter(-near[:, 1], near[:, 0], c="#ff8c00", s=5, label="LiDAR LD19 (last scan)")
    if len(path):
        top.plot(-path[:, 1], path[:, 0], "r-", lw=2)
        top.plot(-path[-1, 1], path[-1, 0], "r^", ms=10, label="robot")
    top.set(title="Top view (below 1.2 m)", xlabel="right of the start [m]", ylabel="ahead [m]",
            aspect="equal", xlim=(-4, 4), ylim=(-4, 4))         # the robot may turn all the way round
    top.legend(loc="lower left")
    side.scatter(pts[:, 0], pts[:, 2], c=col, s=1.5)
    side.axhline(0, color="red", lw=1, label="floor expected at z = 0")
    side.axhline(0.163, color="#ff8c00", lw=1, ls="--", label="LiDAR height")
    side.set(title="Side view", xlabel="ahead [m]", ylabel="height [m]", xlim=(-3.4, 3.4), ylim=(-0.2, 1.3))
    side.legend(loc="upper left")
    fig.tight_layout()
    path_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path_png, dpi=110)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recording", type=Path, help="folder of the recording (with metadata.yaml)")
    ap.add_argument("--save", action="store_true", help="write a .rrd file instead of opening the viewer")
    ap.add_argument("--png", action="store_true", help="also write a top and side view of the final map")
    ap.add_argument("--no-view", action="store_true", help="no Rerun at all")
    ap.add_argument("--fitted-camera", action="store_true",
                    help="use the camera height and tilt fitted to the floor instead of the YAML ones")
    ap.add_argument("--voxel", type=float, default=0.025, help="cell of the accumulated map [m]")
    ap.add_argument("--detail", action="store_true",
                    help="finer map: every depth pixel, 1 cm cells, smaller dots (bigger file)")
    a = ap.parse_args()

    rec = Recording(a.recording.resolve())
    name = a.recording.resolve().name
    mount = load_mounts()["depth_camera"]
    configured = mount
    if a.fitted_camera:
        mount = fitted_mount(rec, mount)
        name += "_fitted"
    stride, min_frames = 2, 3
    if a.detail:
        # Finer cells are seen again less often, so two images are enough.
        a.voxel, stride, min_frames = 0.01, 1, 2
        name += "_detail"
    view, on_frame, target = None, None, None
    last = {"lidar": None}
    if not a.no_view:
        from . import rerun_view as view
        target = RESULTS / f"{name}.rrd" if a.save else None
        view.start(save=target, replay=True, grey=rec.grey)

    def on_frame(n, f, cloud, colours, lidar, path, world):
        if lidar is not None and f.pose is not None:
            last["lidar"] = to_start_frame(lidar, f.pose)
        if view is not None:
            view.log_replay(n, f, cloud, colours, lidar, path, world, final=n == len(rec) - 1,
                            detail=a.detail)

    world, path, stats = process(rec, mount, on_frame, a.voxel, stride, min_frames)
    if a.fitted_camera:
        print("MAP BUILT WITH THE FITTED CAMERA POSE (not the one the robot uses)")
    report(rec, configured, world, path, stats)
    if a.png:
        save_png(RESULTS / f"{name}.png", world, path, last["lidar"])
        print(f"wrote {RESULTS / (name + '.png')}")
    if view is not None:
        print(f"wrote {target}" if target else "sent to the Rerun viewer")


if __name__ == "__main__":
    main()
