"""Voxel fusion, export and the consumers' pure functions (2D projection, box merging)."""
import math

import numpy as np

from agrobot_vegetable_scanner.voxel.consumers import height_band_grid, merge_boxes
from agrobot_vegetable_scanner.voxel.mvs import Keyframe
from agrobot_vegetable_scanner.voxel.voxel_grid import VoxelGrid, bounds_from_depths, load_map

K = (250.0, 250.0, 160.0, 120.0)
W, H = 320, 240


def wall_depth(pose_z=0.0, wall_z=1.0):
    return np.full((H, W), wall_z - pose_z, np.float32)


def pose_x(x):
    T = np.eye(4)
    T[0, 3] = x
    return T


def test_a_wall_becomes_occupied_and_the_space_before_it_free(tmp_path):
    g = VoxelGrid(origin=(-1.0, -1.0, -0.2), shape=(100, 100, 70), res=0.02)
    for x in (-0.05, 0.0, 0.05):                          # three views of a wall at z = 1.0 (needs min_hits 2)
        g.integrate(wall_depth(), pose_x(x), K, stride=2)
    pts = g.occupied_points()
    assert len(pts) > 500
    assert abs(np.median(pts[:, 2]) - 1.0) < 0.03          # the wall plane
    assert pts[:, 2].min() > 0.9
    free = g.logodds.reshape(g.shape)
    i, j, k = [int((c - o) / 0.02) for c, o in zip((0.0, 0.0, 0.5), g.origin)]
    assert float(free[i, j, k]) < 0                        # in front of the wall: free
    g.save(str(tmp_path / "m.npz"))
    p2, res, org = load_map(str(tmp_path / "m.npz"))
    assert res == 0.02 and np.allclose(p2, pts, atol=1e-6)


def test_single_frame_outlier_needs_a_second_hit():
    g = VoxelGrid(origin=(-1.0, -1.0, -0.2), shape=(100, 100, 70), res=0.02)
    d = np.full((H, W), np.nan, np.float32)
    d[110:112, 150:152] = 0.5                              # a stray depth in one frame only
    g.integrate(d, np.eye(4), K, stride=1)
    assert len(g.occupied_points()) == 0
    g.integrate(d, np.eye(4), K, stride=1)                 # seen again from the same place
    assert len(g.occupied_points()) > 0


def test_bounds_cover_the_points_and_the_cameras():
    f = Keyframe(gray=np.zeros((H, W), np.float32), pose=pose_x(0.3))
    f.depth = wall_depth()
    lo, hi = bounds_from_depths([f], K, margin=0.1)
    assert lo[2] < 0.0 and hi[2] > 1.0 and lo[0] < 0.3 - 0.6 and hi[0] > 0.3 + 0.6


def test_height_band_projection_keeps_only_the_robot_band():
    origin, res = np.array([0.0, 0.0, 0.0]), 0.05
    # voxel centres: x = 0.525 / 1.025 / 1.525 / 2.025, y = 0.525; z = 0.125 (in), 0.625 (above), 2.025, 0.275 (in)
    occ = np.array([[10, 10, 2], [20, 10, 12], [30, 10, 40], [40, 10, 5]])
    g = height_band_grid(occ, origin, res, 0.05, 0.45, grid_res=0.05, extent=(0, 0, 3.0, 1.5))
    row = int(0.525 / 0.05)
    assert [int(g.data[row * g.width + c]) for c in (10, 20, 30, 40)] == [100, 0, 0, 100]
    assert int((g.data == 100).sum()) == 2
    assert g.width == 60 and g.height == 30


def test_grid_can_be_forced_to_an_exact_size():
    occ = np.array([[10, 10, 2]])
    g = height_band_grid(occ, np.zeros(3), 0.05, 0.05, 0.45, 0.05, extent=(-2.0, -2.5, 7.65, 2.5), unknown=True,
                         size_cells=(193, 100))
    assert (g.width, g.height) == (193, 100) and g.origin_x == -2.0 and g.origin_y == -2.5
    assert int((g.data == 100).sum()) == 1 and int((g.data == -1).sum()) == 193 * 100 - 1


def test_box_merging_covers_the_voxels_with_few_boxes():
    block = np.array([[i, j, k] for i in range(4) for j in range(3) for k in range(2)] + [[10, 10, 10]])
    boxes = merge_boxes(block)
    assert len(boxes) == 2                                                            # the block + the stray voxel
    covered = sum((b[3] - b[0]) * (b[4] - b[1]) * (b[5] - b[2]) for b in boxes)
    assert covered == len(block)
    assert all(b[3] > b[0] and b[4] > b[1] and b[5] > b[2] for b in boxes)
    assert math.isclose(sum(1 for _ in boxes), 2)


def test_voxels_take_the_camera_colour(tmp_path):
    g = VoxelGrid(origin=(-1.0, -1.0, -0.2), shape=(100, 100, 70), res=0.02)
    img = np.zeros((H, W, 3), np.uint8)
    img[:, :, 0], img[:, :, 1] = 200, 40                        # a uniformly orange-red wall
    for x in (-0.05, 0.0, 0.05):
        g.integrate(wall_depth(), pose_x(x), K, stride=2, rgb=img)
    rgb = g.occupied_colors()
    assert rgb.shape == (len(g.occupied_points()), 3)
    assert np.all(np.abs(rgb.astype(int) - [200, 40, 0]) <= 1)
    g.save(str(tmp_path / "m.npz"))
    assert np.load(str(tmp_path / "m.npz"))["rgb"].shape == rgb.shape


def test_lidar_points_seen_by_the_camera_become_voxels_even_against_the_stereo():
    g = VoxelGrid(origin=(-1.0, -1.0, -0.2), shape=(100, 100, 100), res=0.02)
    rgb = np.full((H, W, 3), (200, 40, 10), np.uint8)
    pts = np.array([[0.01, 0.01, 0.51],           # in view
                    [0.01, 0.01, -0.1],           # behind the camera
                    [0.90, 0.01, 0.51]])          # outside the image
    for x in (0.0, 0.002):
        # the stereo sees a wall further back: free space right through the lidar point
        g.integrate(wall_depth(wall_z=1.0), pose_x(x), K, rgb=rgb)
        assert g.integrate_lidar(pts, pose_x(x), K, rgb) == 1
    occ = g.occupied_points()
    near = occ[np.linalg.norm(occ - pts[0], axis=1) < 0.02]
    assert len(near) == 1
    assert not (np.linalg.norm(occ - pts[2], axis=1) < 0.05).any()
    colour = g.occupied_colors()[np.linalg.norm(occ - pts[0], axis=1) < 0.02][0]
    assert np.abs(colour.astype(int) - (200, 40, 10)).max() <= 2


def test_one_lidar_frame_is_not_enough_and_bounds_include_lidar_points():
    g = VoxelGrid(origin=(-1.0, -1.0, -0.2), shape=(100, 100, 100), res=0.02)
    pts = np.array([[0.01, 0.01, 0.51]])
    g.integrate_lidar(pts, pose_x(0.0), K, np.zeros((H, W, 3), np.uint8))
    assert len(g.occupied_points()) == 0
    f = Keyframe(gray=np.zeros((H, W), np.float32), pose=pose_x(0.0), lidar=np.array([[1.5, 0.0, 0.2]]))
    lo, hi = bounds_from_depths([f], K)
    assert hi[0] >= 1.5 and lo[0] <= 1.5


def test_cleaning_drops_voxels_below_the_floor_and_isolated_ones_but_keeps_lidar():
    g = VoxelGrid(origin=(0.0, 0.0, -0.2), shape=(20, 20, 20), res=0.02, floor_z=-0.03, min_neighbours=3)
    idx = lambda i, j, k: (i * 20 + j) * 20 + k
    patch = [idx(i, j, 15) for i in range(3) for j in range(3)]            # a surface above the floor
    under = [idx(i, j, 2) for i in range(3) for j in range(3)]             # the same below it
    lonely, lidar = idx(10, 10, 15), idx(15, 15, 15)
    for v in patch + under + [lonely]:
        g.logodds[v], g.hits[v] = 3.0, 3
    g.lidar_hits[lidar] = 3
    assert sorted(g._occupied_flat().tolist()) == sorted(patch + [lidar])
