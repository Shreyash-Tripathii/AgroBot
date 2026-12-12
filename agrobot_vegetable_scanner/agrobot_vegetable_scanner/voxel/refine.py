"""Refine the survey's camera poses from the images themselves, before the stereo.

The poses come from TF: localisation, odometry and the arm model. Hobby servos and a hand-measured camera mount leave
the camera several degrees from where TF says, which the stereo cannot survive. This bundle adjustment (without 3D
points) fits one camera-on-robot correction and the intrinsics, shared by all frames, plus a small correction per
keyframe, to feature matches between keyframes (epipolar distance). Priors keep everything near the measured values.
The rotation about the direction of travel only shows in the images when the robot also turns.
"""
from __future__ import annotations

import cv2
import numpy as np
import torch

# 1-sigma priors: shared camera-on-robot rotation / position, focal length (ratio), image centre (px, 640 wide);
# per keyframe rotation / position (arm wobble, odometry noise)
CAM_ROT, CAM_POS, FOCAL, CENTRE = np.radians(8), 0.02, 0.04, 25.0
FRAME_ROT, FRAME_POS = np.radians(0.7), 0.01
MIN_MATCHES = 500
F64 = torch.float64


def match_pairs(frames, K, partners: int = 5, min_inliers: int = 25) -> list:
    """[(i, j, pixels in i, pixels in j)] for nearby keyframes; outliers are rejected from the images alone."""
    fx, fy, cx, cy = K
    Km = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]])
    sift = cv2.SIFT_create(2500, contrastThreshold=0.015)
    feat = [sift.detectAndCompute((f.gray * 255).astype(np.uint8), None) for f in frames]
    matcher = cv2.BFMatcher()
    pairs = []
    for i, a in enumerate(frames):
        found = 0
        for j in range(i + 1, min(i + 25, len(frames)), 2):
            b = frames[j].pose
            baseline = np.linalg.norm(a.pose[:3, 3] - b[:3, 3])
            if not 0.04 <= baseline <= 0.45 or a.pose[:3, 2] @ b[:3, 2] < np.cos(np.radians(30)):
                continue
            (k1, d1), (k2, d2) = feat[i], feat[j]
            if d1 is None or d2 is None or len(k2) < 2:
                continue
            m = [p[0] for p in matcher.knnMatch(d1, d2, k=2) if len(p) == 2 and p[0].distance < 0.75 * p[1].distance]
            if len(m) < min_inliers:
                continue
            p1 = np.float64([k1[x.queryIdx].pt for x in m])
            p2 = np.float64([k2[x.trainIdx].pt for x in m])
            try:
                E, mask = cv2.findEssentialMat(p1, p2, Km, cv2.RANSAC, 0.999, 1.0)
            except cv2.error:                       # degenerate pair
                continue
            if E is None or mask.sum() < min_inliers:
                continue
            inl = mask.ravel() > 0
            pairs.append((i, j, p1[inl], p2[inl]))
            found += 1
            if found >= partners:
                break
    return pairs


def _skew(v: torch.Tensor) -> torch.Tensor:
    z = torch.zeros_like(v[..., 0])
    return torch.stack([z, -v[..., 2], v[..., 1], v[..., 2], z, -v[..., 0], -v[..., 1], v[..., 0], z],
                       -1).reshape(*v.shape[:-1], 3, 3)


def _se3(rotvec: torch.Tensor, t: torch.Tensor) -> torch.Tensor:
    T = torch.eye(4, dtype=F64).repeat(*rotvec.shape[:-1], 1, 1)
    T[..., :3, :3] = torch.linalg.matrix_exp(_skew(rotvec))
    T[..., :3, 3] = t
    return T


def bundle_adjust(poses: list, pairs: list, K, width: int) -> tuple:
    """(refined 4x4 poses, refined (fx, fy, cx, cy), report) from T_world_camera poses and match_pairs() output."""
    base = torch.as_tensor(np.stack(poses), dtype=F64)
    fx, fy, cx, cy = K
    I = torch.cat([torch.full((len(p[2]),), p[0], dtype=torch.long) for p in pairs])
    J = torch.cat([torch.full((len(p[2]),), p[1], dtype=torch.long) for p in pairs])
    P1 = torch.as_tensor(np.concatenate([p[2] for p in pairs]), dtype=F64)
    P2 = torch.as_tensor(np.concatenate([p[3] for p in pairs]), dtype=F64)
    shared = torch.zeros(9, dtype=F64, requires_grad=True)            # all in units of their priors
    own = torch.zeros(len(poses), 6, dtype=F64, requires_grad=True)
    c = CENTRE * width / 640
    shared_s = torch.tensor([CAM_ROT] * 3 + [CAM_POS] * 3 + [FOCAL, c, c], dtype=F64)
    own_s = torch.tensor([FRAME_ROT] * 3 + [FRAME_POS] * 3, dtype=F64)

    def model():
        g, d = shared * shared_s, own * own_s
        P = base @ _se3(g[:3], g[3:6]) @ _se3(d[:, :3], d[:, 3:])
        f = torch.exp(g[6])
        return P, (fx * f, fy * f, cx + g[7], cy + g[8])

    def distance():
        """Sampson distance (px) of every match from its epipolar line."""
        P, (a, b, u0, v0) = model()
        one = torch.ones(len(P1), dtype=F64)
        x1 = torch.stack([(P1[:, 0] - u0) / a, (P1[:, 1] - v0) / b, one], 1)
        x2 = torch.stack([(P2[:, 0] - u0) / a, (P2[:, 1] - v0) / b, one], 1)
        Rj_t = P[J, :3, :3].transpose(1, 2)
        R = Rj_t @ P[I, :3, :3]
        t = (Rj_t @ (P[I, :3, 3] - P[J, :3, 3])[..., None])[..., 0]
        E = _skew(t / t.norm(dim=1, keepdim=True).clamp_min(1e-6)) @ R
        l2 = (E @ x1[..., None])[..., 0]
        l1 = (E.transpose(1, 2) @ x2[..., None])[..., 0]
        return (x2 * l2).sum(1) / torch.sqrt((l2[:, :2] ** 2).sum(1) + (l1[:, :2] ** 2).sum(1) + 1e-18) * (a + b) / 2

    with torch.no_grad():
        before = float(distance().abs().median())
    for params, iters in (([shared], 150), ([shared, own], 400)):       # the shared error first, then each frame
        opt = torch.optim.LBFGS(params, max_iter=iters, line_search_fn="strong_wolfe", history_size=50,
                                tolerance_grad=1e-9, tolerance_change=1e-12)

        def closure():
            opt.zero_grad()
            loss = torch.log1p(distance() ** 2).sum() + 300 * (shared ** 2).sum() + 30 * (own ** 2).sum()
            loss.backward()
            return loss

        opt.step(closure)
    with torch.no_grad():
        P, K4 = model()
        after = float(distance().abs().median())
        g, d = shared * shared_s, own * own_s
        report = {"refine_matches": len(P1), "reprojection_px_before": round(before, 2),
                  "reprojection_px_after": round(after, 2),
                  "camera_correction_deg": [round(float(v), 2) for v in torch.rad2deg(g[:3])],
                  "frame_correction_deg_median": round(float(torch.rad2deg(d[:, :3].norm(dim=1).median())), 2)}
    return list(P.numpy()), tuple(float(v) for v in K4), report


def refine_poses(frames, K, log=print) -> tuple:
    """Update the frames' poses in place; returns (K, report). Too few matches or no gain: nothing changes."""
    pairs = match_pairs(frames, K)
    n = sum(len(p[2]) for p in pairs)
    if n < MIN_MATCHES:
        log(f"refine: only {n} feature matches, keeping the recorded poses")
        return K, {"refine_matches": n}
    poses, K_new, report = bundle_adjust([f.pose for f in frames], pairs, K, frames[0].gray.shape[1])
    if report["reprojection_px_after"] >= report["reprojection_px_before"]:
        log("refine: no improvement, keeping the recorded poses")
        return K, report
    for f, T in zip(frames, poses):
        f.pose = T
    log(f"refine: {n} matches, reprojection {report['reprojection_px_before']} -> {report['reprojection_px_after']} px; "
        f"camera was off by {report['camera_correction_deg']} deg (x pitch, y yaw, z roll)")
    return K_new, report
