"""Pose refinement recovers a camera that is rotated against where the poses say it is."""
import numpy as np
from scipy.spatial.transform import Rotation

from agrobot_vegetable_scanner.voxel.refine import bundle_adjust

K = (600.0, 600.0, 320.0, 180.0)


def camera(x, y, yaw):
    """Optical pose of a camera looking along world +y, driven to (x, y) and turned by yaw."""
    T = np.eye(4)
    T[:3, :3] = Rotation.from_euler("z", yaw).as_matrix() @ np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]])
    T[:3, 3] = (x, y, 0.35)
    return T


def test_a_rotated_camera_is_found_from_matches():
    rng = np.random.default_rng(0)
    pts = rng.uniform((-0.8, 0.6, 0.0), (1.8, 2.5, 0.8), (600, 3))
    # with turns: on a straight drive the images say nothing about a rotation around the direction of travel
    recorded = [camera(0.1 * i, 0.15 * np.sin(0.9 * i), 0.5 * np.sin(0.7 * i)) for i in range(10)]
    error = np.eye(4)
    error[:3, :3] = Rotation.from_euler("xyz", [6.0, -3.0, 2.0], degrees=True).as_matrix()
    true = [T @ error for T in recorded]
    pixels = []
    for T in true:
        c = (pts - T[:3, 3]) @ T[:3, :3]
        uv = c[:, :2] / c[:, 2:] * K[0] + K[2:]
        seen = (c[:, 2] > 0.1) & (uv >= 0).all(1) & (uv[:, 0] < 640) & (uv[:, 1] < 360)
        pixels.append((uv + rng.normal(0, 0.2, uv.shape), seen))
    pairs = []
    for i in range(10):
        for j in range(i + 1, min(i + 4, 10)):
            both = pixels[i][1] & pixels[j][1]
            pairs.append((i, j, pixels[i][0][both], pixels[j][0][both]))
    poses, _, report = bundle_adjust(recorded, pairs, K, 640)
    assert report["reprojection_px_before"] > 1.0 and report["reprojection_px_after"] < 0.4
    for got, want in zip(poses, true):
        turn = Rotation.from_matrix(got[:3, :3].T @ want[:3, :3]).magnitude()
        assert np.degrees(turn) < 1.0
