import numpy as np
import pytest

from visualization.cloud import (LIDAR_HEIGHT, Intrinsics, Mount, depth_to_cloud, floor_height, in_view,
                                 lidar_cloud_gap, lidar_to_cloud, load_mounts, split_line)

K = Intrinsics(fx=100.0, fy=100.0, cx=2.0, cy=1.0, width=5, height=3)


def test_pixel_to_point_axes():
    mount = Mount.from_angles(0.1, 0.0, 0.2)                 # looks straight ahead
    depth = np.zeros((3, 5))
    depth[1, 2] = 1.0                                        # centre pixel
    depth[2, 4] = 2.0                                        # right of and below the centre
    pts = depth_to_cloud(depth, K, mount)
    assert np.allclose(pts[0], [1.1, 0.0, 0.2])
    assert np.allclose(pts[1], [2.1, -0.04, 0.18])           # right is -y, down is -z


def test_invalid_and_far_pixels_are_dropped():
    depth = np.array([[0.0, np.nan, np.inf, 0.05, 5.0]] * 3)
    assert depth_to_cloud(depth, K, Mount.from_angles(0, 0, 0)).shape == (0, 3)


def test_wrong_image_size_is_an_error():
    with pytest.raises(ValueError):
        depth_to_cloud(np.ones((4, 4)), K, Mount.from_angles(0, 0, 0))


def test_mounts_come_from_the_robot_parameters():
    m = load_mounts()
    assert set(m) == {"depth_camera", "front_camera", "rear_camera"}
    assert m["depth_camera"].position[0] > 0 > m["rear_camera"].position[0]
    ahead = m["depth_camera"].to_robot([0, 0, 1.0]) - m["depth_camera"].position
    assert ahead[0] > 0.99 and ahead[2] > 0                  # forward, tilted a little up


def test_lidar_cloud_and_line_pieces():
    pts = lidar_to_cloud([0.0, 0.05, np.pi / 2, 0.2], [1.0, 1.0, 2.0, np.inf])
    assert pts.shape == (3, 3) and np.allclose(pts[:, 2], LIDAR_HEIGHT)
    assert np.allclose(pts[2, :2], [0.0, 2.0])
    assert [len(p) for p in split_line(pts)] == [2]          # the far point is not joined to the others
    assert split_line(pts[:0]) == []


def test_gap_detects_a_misplaced_sensor():
    y = np.linspace(-0.5, 0.5, 201)
    wall = np.stack([np.full(201, 2.0), y, np.full(201, LIDAR_HEIGHT)], 1)
    lidar = wall[::20]
    assert np.nanmax(lidar_cloud_gap(lidar, wall)) < 1e-9
    assert np.isclose(np.nanmedian(lidar_cloud_gap(lidar, wall + [0.08, 0, 0])), 0.08)
    # A cloud at another height says nothing about the scan plane.
    assert np.isnan(lidar_cloud_gap(lidar, wall + [0, 0, 0.1])).all()


def test_in_view_matches_the_projection():
    mount = Mount.from_angles(0.0, 0.0, 0.0)
    cam = Intrinsics(fx=100.0, fy=100.0, cx=50.0, cy=50.0, width=101, height=101)   # +-26.6 deg
    pts = [[1.0, 0.0, 0.0], [1.0, 0.45, 0.0], [1.0, 0.6, 0.0], [-1.0, 0.0, 0.0], [3.5, 0.0, 0.0]]
    assert in_view(pts, cam, mount).tolist() == [True, True, False, False, False]


def test_floor_height_shows_a_wrong_camera_height():
    x, y = np.meshgrid(np.linspace(0.3, 0.8, 30), np.linspace(-0.2, 0.2, 30))
    floor = np.stack([x.ravel(), y.ravel(), np.full(x.size, -0.026)], 1)
    assert np.isclose(floor_height(floor), -0.026)
    assert floor_height(floor[:10]) is None
