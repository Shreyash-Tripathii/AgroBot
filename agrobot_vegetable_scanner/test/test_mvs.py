"""Plane-sweep stereo on a synthetic scene rendered from known poses (two textured planes at different depths)."""
import cv2
import numpy as np

from agrobot_vegetable_scanner.voxel.mvs import (Keyframe, MvsParams, consistency_filter, estimate_all, estimate_depth,
                                       select_neighbours)

K = (250.0, 250.0, 160.0, 120.0)
W, H = 320, 240
Z_NEAR, Z_FAR = 0.9, 1.4


def texture(seed=0, size=1024):
    rng = np.random.default_rng(seed)
    t = np.zeros((size, size), np.float32)
    for s, a in ((4, 0.5), (16, 0.3), (64, 0.2)):         # multi-scale noise, like soil / leaves
        small = rng.random((size // s, size // s)).astype(np.float32)
        t += a * cv2.resize(small, (size, size), interpolation=cv2.INTER_CUBIC)
    return (t - t.min()) / np.ptp(t)


def pose_at(x, yaw=0.0):
    """Optical frame looking along world +z, shifted x metres (and optionally yawed)."""
    c, s = np.cos(yaw), np.sin(yaw)
    T = np.eye(4)
    T[:3, :3] = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    T[0, 3] = x
    return T


def render(pose, tex):
    """Gray image of two fronto planes: z=Z_NEAR for world x<0, else Z_FAR (textures in world x, y)."""
    fx, fy, cx, cy = K
    v, u = np.mgrid[0:H, 0:W].astype(np.float32)
    rays = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones_like(u)], -1) @ pose[:3, :3].T
    o = pose[:3, 3]
    img = np.zeros((H, W), np.float32)
    hit = {}
    for name, z in (("near", Z_NEAR), ("far", Z_FAR)):
        t = (z - o[2]) / rays[..., 2]
        hit[name] = (o[0] + t * rays[..., 0], o[1] + t * rays[..., 1])
    use_near = hit["near"][0] < 0
    for name, sel in (("near", use_near), ("far", ~use_near)):
        x, y = hit[name]
        samp = cv2.remap(tex, (x * 350 + 512).astype(np.float32), (y * 350 + 512).astype(np.float32), cv2.INTER_LINEAR)
        img[sel] = samp[sel]
    return img


def scene(xs, yaws=None):
    tex = texture()
    yaws = yaws or [0.0] * len(xs)
    frames = []
    for x, yw in zip(xs, yaws):
        pose = pose_at(x, yw)
        img = render(pose, tex)
        frames.append(Keyframe(gray=img, pose=pose))
    return frames


def true_depth(pose):
    """z-depth in the camera frame of the same two-plane world."""
    fx, fy, cx, cy = K
    v, u = np.mgrid[0:H, 0:W].astype(np.float32)
    rays = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones_like(u)], -1) @ pose[:3, :3].T
    o = pose[:3, 3]
    tn = (Z_NEAR - o[2]) / rays[..., 2]
    tf = (Z_FAR - o[2]) / rays[..., 2]
    near = (o[0] + tn * rays[..., 0]) < 0
    t = np.where(near, tn, tf)
    return (t * 1.0).astype(np.float32)        # rays have unit z in the camera frame; t is the camera-frame z-depth


def test_neighbour_selection_respects_baseline_and_angle():
    frames = scene([0.0, 0.01, 0.06, 0.12, 0.40])
    ns = select_neighbours(frames, 0)
    assert 2 in ns and 3 in ns and 1 not in ns and 4 not in ns
    frames[2] = Keyframe(gray=frames[2].gray, pose=pose_at(0.06, yaw=0.9))       # looks 52 degrees away
    assert 2 not in select_neighbours(frames, 0)


def test_depth_of_two_planes_from_sideways_motion():
    frames = scene([-0.10, -0.05, 0.0, 0.05, 0.10])
    i = 2
    d = estimate_depth(frames, i, K, [0, 1, 3, 4], MvsParams())
    gt = true_depth(frames[i].pose)
    ok = np.isfinite(d)
    assert ok.mean() > 0.6
    rel = np.abs(d[ok] - gt[ok]) / gt[ok]
    assert np.median(rel) < 0.02
    assert (rel < 0.05).mean() > 0.9


def test_works_with_a_rotating_camera_too():
    """Camera swinging about a point (like the arm): small baseline from the rotation, plus a view-direction change."""
    frames = scene([0.0, 0.03, 0.06, 0.09], yaws=[0.00, 0.03, 0.06, 0.09])
    d = estimate_depth(frames, 1, K, [0, 2, 3], MvsParams())
    gt = true_depth(frames[1].pose)
    ok = np.isfinite(d)
    assert ok.mean() > 0.4 and np.median(np.abs(d[ok] - gt[ok]) / gt[ok]) < 0.04


def test_consistency_filter_removes_a_wrong_depth_and_keeps_good_ones():
    frames = scene([-0.10, -0.05, 0.0, 0.05, 0.10])
    stats = estimate_all(frames, K, MvsParams(), n_neighbours=4, b_min=0.03, b_max=0.2)
    assert stats["kept_pixels"] > 0.3 * stats["raw_pixels"]
    f = frames[2]
    n = [0, 1, 3, 4]
    f.depth = np.full_like(f.depth, np.nan)
    f.depth[100:140, 100:140] = 3.0                       # a depth that no neighbour supports
    out = consistency_filter(frames, 2, K, n, MvsParams())
    assert np.isfinite(out[100:140, 100:140]).mean() < 0.1


def test_flat_region_is_rejected_not_hallucinated():
    frames = scene([-0.05, 0.0, 0.05])
    for f in frames:
        f.gray[:] = 0.5                                    # no texture at all
    d = estimate_depth(frames, 1, K, [0, 2], MvsParams())
    assert np.isfinite(d).mean() < 0.02
