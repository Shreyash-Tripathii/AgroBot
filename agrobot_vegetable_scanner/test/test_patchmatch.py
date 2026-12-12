"""PatchMatch finds the depth of a surface seen at a steep angle, starting from random guesses."""
import numpy as np

from agrobot_vegetable_scanner.voxel.mvs import Keyframe, MvsParams
from agrobot_vegetable_scanner.voxel.patchmatch import patchmatch_depth
from test_mvs import texture

import cv2

K = (120.0, 120.0, 80.0, 60.0)
W, H = 160, 120


def floor_view(x):
    """A camera 0.35 m above a textured floor, looking 25 deg down, shifted x sideways: (image, true depth)."""
    a = np.radians(25)
    pose = np.eye(4)
    pose[:3, :3] = np.array([[1, 0, 0], [0, -np.sin(a), np.cos(a)], [0, -np.cos(a), -np.sin(a)]])
    pose[:3, 3] = (x, 0.0, 0.35)
    v, u = np.mgrid[0:H, 0:W].astype(np.float32)
    rays = np.stack([(u - K[2]) / K[0], (v - K[3]) / K[1], np.ones_like(u)], -1) @ pose[:3, :3].T
    t = np.where(rays[..., 2] < -0.05, -pose[2, 3] / np.minimum(rays[..., 2], -0.05), np.nan).astype(np.float32)
    gx, gy = pose[0, 3] + t * rays[..., 0], pose[1, 3] + t * rays[..., 1]
    img = cv2.remap(texture(), np.nan_to_num(gx * 150 + 512).astype(np.float32),
                    np.nan_to_num(gy * 150 + 200).astype(np.float32), cv2.INTER_LINEAR)
    return Keyframe(gray=img.astype(np.float32), pose=pose), t


def test_a_floor_at_a_steep_angle_gets_the_right_depth():
    views = [floor_view(x) for x in (0.0, -0.08, 0.08)]
    frames = [v[0] for v in views]
    got = patchmatch_depth(frames, 0, K, [1, 2], MvsParams(d_min=0.2, d_max=3.0, patchmatch=4))
    truth = views[0][1]
    inner = np.zeros((H, W), bool)
    inner[10:-10, 20:-20] = True
    inner &= np.isfinite(truth) & (truth < 2.0)
    both = inner & np.isfinite(got)
    assert both.sum() > 0.7 * inner.sum()
    assert np.median(np.abs(got[both] - truth[both]) / truth[both]) < 0.02
