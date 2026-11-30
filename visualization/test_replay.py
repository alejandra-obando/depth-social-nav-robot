import numpy as np
import pytest

from visualization.bag import match_topics, nearest
from visualization.cloud import (Intrinsics, Mount, VoxelMap, colour_points, depth_to_cloud, fit_floor,
                                 to_start_frame)


def test_topics_with_and_without_the_camera_prefix():
    for prefix in ("", "/camera"):
        found = match_topics([f"{prefix}/d415/depth/image_rect_raw", "/scan", "/odometry/filtered"])
        assert found == {"depth": f"{prefix}/d415/depth/image_rect_raw", "scan": "/scan",
                         "odom": "/odometry/filtered"}
    with pytest.raises(ValueError):
        match_topics(["/a/scan", "/b/scan"])


def test_grey_topic_and_image():
    from types import SimpleNamespace as NS
    from visualization.bag import _grey_rgb
    assert match_topics(["/camera/d415/infra1/image_rect_raw"]) == {"infra": "/camera/d415/infra1/image_rect_raw"}
    msg = NS(encoding="mono8", height=2, width=3, step=4, data=bytes([1, 2, 3, 0, 4, 5, 6, 0]))
    img = _grey_rgb(msg)
    assert img.shape == (2, 3, 3) and img[1, 2].tolist() == [39, 39, 39]      # 255 * sqrt(6 / 255)


def test_nearest_in_time():
    t = np.array([1.0, 2.0, 3.0])
    assert nearest(t, 2.04, 0.05) == 1 and nearest(t, 0.99, 0.05) == 0 and nearest(t, 3.04, 0.05) == 2
    assert nearest(t, 2.5, 0.05) is None and nearest(t[:0], 1.0, 1.0) is None


def test_start_frame_moves_and_turns_the_points():
    p = to_start_frame(np.array([[1.0, 0.0, 0.3]]), (2.0, 1.0, np.pi / 2))
    assert np.allclose(p, [[2.0, 2.0, 0.3]])


def test_colour_follows_the_extrinsics():
    mount = Mount.from_angles(0.0, 0.0, 0.0)
    k = Intrinsics(100.0, 100.0, 5.0, 5.0, 11, 11)
    image = np.zeros((11, 11, 3), np.uint8)
    image[:, :, 0] = np.arange(11)[None, :] * 20          # red grows to the right
    image[:, :, 1] = np.arange(11)[:, None] * 20          # green grows downwards
    point = np.array([[1.0, 0.0, 0.0]])
    identity = [1, 0, 0, 0, 1, 0, 0, 0, 1]
    assert colour_points(point, mount, identity, [0, 0, 0], image, k)[0][0].tolist() == [100, 100, 0]
    assert colour_points(point, mount, identity, [0.02, 0, 0], image, k)[0][0].tolist() == [140, 100, 0]
    # Stored by columns: these nine numbers turn the optical z axis towards +x (right).
    a = np.arctan(0.03)
    R = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
    assert colour_points(point, mount, R.flatten(order="F"), [0, 0, 0], image, k)[0][0].tolist() == [160, 100, 0]
    colours, ok = colour_points(np.array([[1.0, 2.0, 0.0]]), mount, identity, [0, 0, 0], image, k)
    assert not ok[0] and colours[0].tolist() == [128, 128, 128]


def test_voxel_map_needs_to_see_a_cell_several_times():
    m = VoxelMap(size=0.1, min_frames=2)
    grey = np.full((2, 3), 128, np.uint8)
    m.add(np.array([[0.01, 0.01, 0.0], [0.02, 0.02, 0.0]]), grey)       # one image, one cell
    assert len(m.cloud()[0]) == 0
    m.add(np.array([[0.03, 0.03, 0.0], [0.5, 0.0, 0.0]]), grey)
    assert len(m.cloud()[0]) == 1


def test_voxel_map_keeps_a_colour_when_seen_again_without_it():
    m = VoxelMap(size=0.1, min_frames=1)
    red, grey = np.array([[200, 0, 0]], np.uint8), np.array([[128, 128, 128]], np.uint8)
    p = np.array([[0.01, 0.01, 0.0]])
    m.add(p, grey, [False])
    m.add(p, red, [True])
    m.add(p, grey, [False])
    assert m.cloud()[1].tolist() == red.tolist()
    # Within one image the point with colour wins, whatever its order.
    m2 = VoxelMap(size=0.1, min_frames=1)
    m2.add(np.vstack([p, p + 0.01]), np.vstack([grey, red]), [False, True])
    assert m2.cloud()[1].tolist() == red.tolist()


def test_floor_fit_recovers_the_camera_pose():
    k = Intrinsics.from_fov(212, 120, 44.0)
    mount = Mount.from_angles(0.16, 0.0, 0.10, pitch=np.radians(3))
    v, u = np.mgrid[0:120, 0:212]
    rays = np.stack([(u - k.cx) / k.fx, (v - k.cy) / k.fy, np.ones_like(u, float)], -1)
    down = (rays @ mount.rotation.T)[..., 2]                      # z of each ray in the floor frame
    depth = np.where(down < -0.03, -0.10 / np.minimum(down, -0.03), 0.0)
    cloud = depth_to_cloud(depth, k, mount)
    optical = (cloud - mount.position) @ mount.rotation
    noise = np.random.default_rng(0).normal(0, 0.002, optical.shape)
    wall = np.random.default_rng(1).uniform([-0.5, -0.3, 1.0], [0.5, 0.05, 1.01], (300, 3))
    height, pitch, roll, share = fit_floor(np.vstack([optical + noise, wall]))
    assert abs(height - 0.10) < 0.002 and abs(np.degrees(pitch) - 3) < 0.3 and abs(roll) < np.radians(0.3)
    assert share > 0.8
