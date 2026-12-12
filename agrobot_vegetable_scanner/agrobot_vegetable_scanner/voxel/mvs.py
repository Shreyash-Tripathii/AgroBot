"""Plane-sweep multi-view stereo with known camera poses (torch; CUDA if available).

A keyframe's depth is found by testing fronto-parallel planes (sampled uniformly in inverse depth) in its own camera
frame: for each plane every neighbour keyframe is warped into the reference view by the plane-induced homography and
compared with the reference by 7x7 zero-mean normalised cross-correlation (ZNCC). Per pixel the best neighbours
(best `top_k` costs) are averaged, which tolerates occlusions, then the plane with the lowest cost is refined to
sub-plane precision. No rectification is needed, so the baseline may come from the base driving or from the arm
swinging the camera. Pixels with low texture, a weak or ambiguous minimum are rejected; `consistency_filter` then
keeps only depths that agree with the neighbours' own depth maps.

Conventions: pose = 4x4 T_world_camera of the OPTICAL frame (x right, y down, z forward); K = (fx, fy, cx, cy).
"""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np
import torch
import torch.nn.functional as F

DEVICE = torch.device("cuda" if torch.cuda.is_available() else "cpu")


@dataclass
class Keyframe:
    gray: np.ndarray        # float32 HxW in [0, 1], already resized to the working resolution
    pose: np.ndarray        # 4x4 T_world_camera (optical frame)
    stamp: float = 0.0
    depth: np.ndarray | None = None      # filled by estimate_depth (m, NaN = invalid)
    rgb: np.ndarray | None = None        # uint8 HxWx3 RGB at the working resolution (colours the voxels)
    lidar: np.ndarray | None = None      # N x 3 world points of the lidar scan nearest in time to the image


@dataclass
class MvsParams:
    d_min: float = 0.2
    d_max: float = 2.5
    planes: int = 96
    window: int = 7
    top_k: int = 2                  # best-k neighbours averaged per pixel and plane (occlusion robust)
    min_zncc: float = 0.6           # best score must exceed this
    min_margin: float = 0.12        # best cost must beat the best non-adjacent plane by this
    min_texture: float = 0.012      # local std of the reference (flat regions match anything)
    consistency_tol: float = 0.03   # relative depth agreement with a neighbour's depth map
    min_consistent: int = 1         # neighbours that must agree (of those with a valid depth there)
    sgm_p1: float = 0.0             # semi-global matching penalty for a one-plane step between pixels; 0 = off
    sgm_p2: float = 0.0             # penalty for a bigger step
    speckle: int = 0                # drop depth blobs smaller than this many pixels (stray wrong matches); 0 = off
    patchmatch: int = 0             # PatchMatch iterations that refine each depth with tilted planes; 0 = off


def _grid(h: int, w: int, device) -> torch.Tensor:
    v, u = torch.meshgrid(torch.arange(h, device=device, dtype=torch.float32),
                          torch.arange(w, device=device, dtype=torch.float32), indexing="ij")
    return torch.stack([u, v, torch.ones_like(u)], dim=0).reshape(3, -1)       # 3 x HW (homogeneous pixels)


def _rays(K, h, w, device) -> torch.Tensor:
    fx, fy, cx, cy = K
    g = _grid(h, w, device)
    return torch.stack([(g[0] - cx) / fx, (g[1] - cy) / fy, torch.ones_like(g[0])], dim=0)   # 3 x HW, z = 1


def relative_pose(pose_ref: np.ndarray, pose_n: np.ndarray) -> np.ndarray:
    """T_neighbour_reference: maps points from the reference camera frame into the neighbour's."""
    return np.linalg.inv(pose_n) @ pose_ref


def select_neighbours(frames: list[Keyframe], i: int, n: int = 4, b_min: float = 0.03, b_max: float = 0.15,
                      max_angle_deg: float = 20.0) -> list[int]:
    """Neighbours of frame i with a usable baseline and a similar viewing direction, spread over the baseline range."""
    ref = frames[i].pose
    cands = []
    for j, f in enumerate(frames):
        if j == i:
            continue
        b = float(np.linalg.norm(f.pose[:3, 3] - ref[:3, 3]))
        cosang = float(np.clip(ref[:3, 2] @ f.pose[:3, 2], -1.0, 1.0))
        if b_min <= b <= b_max and np.degrees(np.arccos(cosang)) <= max_angle_deg:
            cands.append((b, j))
    cands.sort()
    if len(cands) <= n:
        return [j for _, j in cands]
    pick = np.linspace(0, len(cands) - 1, n).round().astype(int)
    return [cands[k][1] for k in pick]


@torch.jit.script
def _sgm_path(cost: torch.Tensor, p1: float, p2: float) -> torch.Tensor:
    """One semi-global matching path, left to right along the last dim of a D x H x W cost volume."""
    out = torch.empty_like(cost)
    prev = cost[:, :, 0]
    out[:, :, 0] = prev
    for x in range(1, cost.shape[2]):
        low = prev.amin(dim=0)
        step = torch.minimum(torch.cat([prev[:1], prev[:-1]]), torch.cat([prev[1:], prev[-1:]])) + p1
        prev = cost[:, :, x] + torch.minimum(torch.minimum(prev, step), low + p2) - low
        out[:, :, x] = prev
    return out


def sgm(cost: torch.Tensor, p1: float, p2: float) -> torch.Tensor:
    """Smooth a D x H x W cost volume along 4 directions (Hirschmueller's SGM on plane-sweep depths): a pixel with an
    ambiguous match takes the depth its neighbours support, unless its own evidence is clearly different."""
    t = cost.transpose(1, 2)
    h = _sgm_path(cost, p1, p2) + _sgm_path(cost.flip(2), p1, p2).flip(2)
    v = _sgm_path(t, p1, p2) + _sgm_path(t.flip(2), p1, p2).flip(2)
    return (h + v.transpose(1, 2)) / 4


def _zncc_cost(ref: torch.Tensor, warped: torch.Tensor, valid: torch.Tensor, win: int) -> torch.Tensor:
    """1 - ZNCC over a win x win window for every plane. ref 1x1xHxW, warped Dx1xHxW, valid Dx1xHxW -> DxHxW."""
    pad = win // 2
    pool = lambda x: F.avg_pool2d(x, win, stride=1, padding=pad, count_include_pad=False)
    mr, mn = pool(ref), pool(warped)
    var_r = (pool(ref * ref) - mr * mr).clamp_min(0)
    var_n = (pool(warped * warped) - mn * mn).clamp_min(0)
    cov = pool(ref * warped) - mr * mn
    ncc = cov / torch.sqrt((var_r + 1e-5) * (var_n + 1e-5))
    cost = 1.0 - ncc.clamp(-1, 1)
    vmask = F.avg_pool2d(valid.float(), win, stride=1, padding=pad, count_include_pad=False) > 0.99
    return torch.where(vmask, cost, torch.full_like(cost, 2.0))[:, 0]


@torch.no_grad()
def estimate_depth(frames: list[Keyframe], i: int, K, neighbours: list[int], p: MvsParams = MvsParams()) -> np.ndarray:
    """Depth map (m, NaN where unreliable) of frames[i] from its neighbours."""
    dev = DEVICE
    ref = frames[i]
    h, w = ref.gray.shape
    if not neighbours:                                   # nothing to match against: no depth for this frame
        return np.full((h, w), np.nan, dtype=np.float32)
    fx, fy, cx, cy = K
    inv = torch.linspace(1.0 / p.d_max, 1.0 / p.d_min, p.planes, device=dev)             # inverse depth samples
    depths = 1.0 / inv                                                                    # D
    rays = _rays(K, h, w, dev)                                                            # 3 x HW (z = 1)
    pts = depths[:, None, None] * rays[None]                                              # D x 3 x HW, reference frame
    ref_t = torch.from_numpy(ref.gray).to(dev)[None, None]
    costs = []
    for j in neighbours:
        T = torch.from_numpy(relative_pose(ref.pose, frames[j].pose)).float().to(dev)
        pn = T[:3, :3] @ pts + T[:3, 3:4]                                                 # D x 3 x HW, neighbour frame
        z = pn[:, 2].clamp_min(1e-3)
        u, v = fx * pn[:, 0] / z + cx, fy * pn[:, 1] / z + cy
        inside = (u >= 1) & (u <= w - 2) & (v >= 1) & (v <= h - 2) & (pn[:, 2] > 0.05)
        grid = torch.stack([2 * u / (w - 1) - 1, 2 * v / (h - 1) - 1], dim=-1).reshape(p.planes, h, w, 2)
        nb = torch.from_numpy(frames[j].gray).to(dev)[None, None].expand(p.planes, 1, h, w)
        warped = F.grid_sample(nb, grid, mode="bilinear", padding_mode="zeros", align_corners=True)
        costs.append(_zncc_cost(ref_t, warped, inside.reshape(p.planes, 1, h, w), p.window))
    stack = torch.stack(costs, dim=0)                                                     # N x D x H x W
    k = min(p.top_k, stack.shape[0])
    agg = stack.topk(k, dim=0, largest=False).values.mean(dim=0)                          # D x H x W
    raw = agg
    if p.sgm_p1 > 0:
        agg = sgm(agg, p.sgm_p1, p.sgm_p2)
    best, idx = agg.min(dim=0)                                                            # H x W
    # sub-plane refinement (parabola through the three costs around the minimum, in inverse-depth index)
    i0 = idx.clamp(1, p.planes - 2)
    c0 = agg.gather(0, (i0 - 1)[None])[0]
    c1 = agg.gather(0, i0[None])[0]
    c2 = agg.gather(0, (i0 + 1)[None])[0]
    denom = (c0 - 2 * c1 + c2)
    off = torch.where(denom.abs() > 1e-6, 0.5 * (c0 - c2) / denom, torch.zeros_like(denom)).clamp(-1, 1)
    inv_best = inv[i0] + off * (inv[1] - inv[0])
    # ambiguity: second-best cost among planes at least 3 apart
    far = (torch.arange(p.planes, device=dev)[:, None, None] - idx[None]).abs() > 2
    second = torch.where(far, agg, torch.full_like(agg, 2.0)).min(dim=0).values
    # texture: local std of the reference
    pool = lambda x: F.avg_pool2d(x, p.window, stride=1, padding=p.window // 2, count_include_pad=False)
    std = (pool(ref_t * ref_t) - pool(ref_t) ** 2).clamp_min(0).sqrt()[0, 0]
    match = 1.0 - raw.gather(0, idx[None])[0]                   # the images' own score at the chosen depth
    ok = (match > p.min_zncc) & ((second - best) > p.min_margin) & (std > p.min_texture) & \
        (idx > 0) & (idx < p.planes - 1)
    depth = torch.where(ok, 1.0 / inv_best.clamp_min(1e-6), torch.full_like(best, float("nan")))
    return depth.cpu().numpy()


@torch.no_grad()
def consistency_filter(frames: list[Keyframe], i: int, K, neighbours: list[int], p: MvsParams = MvsParams()) -> np.ndarray:
    """Keep the depths of frames[i] that agree (within consistency_tol) with at least p.min_consistent neighbours'
    depth maps, counting only neighbours that have a valid depth at the reprojected pixel."""
    dev = DEVICE
    ref = frames[i]
    h, w = ref.depth.shape
    fx, fy, cx, cy = K
    d = torch.from_numpy(ref.depth).to(dev).reshape(-1)
    valid = torch.isfinite(d)
    pts = _rays(K, h, w, dev) * torch.nan_to_num(d, nan=1.0)[None]                         # 3 x HW
    agree = torch.zeros(h * w, device=dev)
    seen = torch.zeros(h * w, device=dev)
    for j in neighbours:
        if frames[j].depth is None:
            continue
        T = torch.from_numpy(relative_pose(ref.pose, frames[j].pose)).float().to(dev)
        pn = T[:3, :3] @ pts + T[:3, 3:4]
        z = pn[2].clamp_min(1e-3)
        u, v = torch.round(fx * pn[0] / z + cx).long(), torch.round(fy * pn[1] / z + cy).long()
        inside = (u >= 0) & (u < w) & (v >= 0) & (v < h) & (pn[2] > 0.05)
        dn = torch.from_numpy(frames[j].depth).to(dev)[v.clamp(0, h - 1), u.clamp(0, w - 1)]
        has = inside & torch.isfinite(dn)
        seen += has.float()
        agree += (has & ((dn - pn[2]).abs() < p.consistency_tol * pn[2])).float()
    keep = valid & (agree >= p.min_consistent)
    return torch.where(keep, d, torch.full_like(d, float("nan"))).reshape(h, w).cpu().numpy()


def remove_speckles(depth: np.ndarray, size: int, step: float = 0.04) -> np.ndarray:
    """Depth without the connected blobs (neighbours within `step` m) smaller than `size` pixels."""
    mm = np.where(np.isfinite(depth), depth * 1000, 0).astype(np.int16)
    cv2.filterSpeckles(mm, 0, size, int(step * 1000))
    return np.where(mm > 0, depth, np.nan).astype(np.float32)


def estimate_all(frames: list[Keyframe], K, p: MvsParams = MvsParams(), n_neighbours: int = 4,
                 b_min: float = 0.03, b_max: float = 0.15, progress=None, n_check: int | None = None) -> dict:
    """Depth for every keyframe that has neighbours, then the consistency filter (against `n_check` neighbours'
    depth maps; default: the ones used for matching). Returns stats."""
    nbrs = {i: select_neighbours(frames, i, n_neighbours, b_min, b_max) for i in range(len(frames))}
    done = 0
    for i, ns in nbrs.items():
        if not ns:
            continue
        frames[i].depth = estimate_depth(frames, i, K, ns, p)
        if p.patchmatch:
            from .patchmatch import patchmatch_depth            # (imports this module)
            frames[i].depth = patchmatch_depth(frames, i, K, ns, p, init=frames[i].depth)
        done += 1
        if progress:
            progress(done, len(frames))
    raw = [int(np.isfinite(f.depth).sum()) for f in frames if f.depth is not None]
    for i, ns in nbrs.items():
        if frames[i].depth is not None:
            if n_check:
                ns = select_neighbours(frames, i, n_check, b_min, b_max)
            frames[i].depth = consistency_filter(frames, i, K, ns, p)
    if p.speckle:
        for f in frames:
            if f.depth is not None:
                f.depth = remove_speckles(f.depth, p.speckle)
    kept = [int(np.isfinite(f.depth).sum()) for f in frames if f.depth is not None]
    return {"frames": len(frames), "with_depth": done, "raw_pixels": sum(raw), "kept_pixels": sum(kept)}
