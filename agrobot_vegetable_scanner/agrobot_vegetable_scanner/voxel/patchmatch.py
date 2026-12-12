"""PatchMatch multi-view stereo (torch; GPU): every pixel gets its own tilted plane.

The plane sweep assumes surfaces face the camera. PatchMatch gives each pixel a depth AND a surface normal, starts
from a guess (the sweep's depth where it has one, random elsewhere) and improves it by trying the planes of its
neighbours (a good plane spreads along its surface) and random changes that shrink every iteration. The matching
window weights the pixels that look like the centre one, so a thin rod is matched as a rod, not as the background
around it. Red and black pixels are updated in turn, so a whole colour runs at once (Galliani et al., Gipuma).
"""
from __future__ import annotations

import numpy as np
import torch
import torch.nn.functional as F

from .mvs import DEVICE, relative_pose

WINDOW, STEP = 11, 2                    # matching window (px), sampled every STEP: 6 x 6 samples
SIGMA_COLOUR, SIGMA_SPACE = 0.1, 6.0    # window weights: similar grey value, close to the centre
MAX_COST = 0.5                          # 1 - weighted correlation above this: no depth
NEAR = ((0, -1), (0, 1), (-1, 0), (1, 0), (0, -5), (0, 5), (-5, 0), (5, 0))   # odd offsets: the other colour


@torch.no_grad()
def patchmatch_depth(frames, i: int, K, neighbours: list, p, init: np.ndarray | None = None) -> np.ndarray:
    """Depth map (m, NaN where unreliable) of frames[i]; p: MvsParams (p.patchmatch = iterations)."""
    gen = torch.Generator(device=DEVICE).manual_seed(i)
    rand = lambda *shape: torch.rand(*shape, device=DEVICE, generator=gen)
    randn = lambda *shape: torch.randn(*shape, device=DEVICE, generator=gen)
    ref = torch.from_numpy(frames[i].gray).to(DEVICE)
    h, w = ref.shape
    fx, fy, cx, cy = K
    src = torch.stack([torch.from_numpy(frames[j].gray) for j in neighbours]).to(DEVICE)[:, None]
    T = torch.from_numpy(np.stack([relative_pose(frames[i].pose, frames[j].pose) for j in neighbours])).float().to(DEVICE)

    def rays_of(u, v):
        return torch.stack([(u - cx) / fx, (v - cy) / fy, torch.ones_like(u)], -1)

    v_all, u_all = torch.meshgrid(torch.arange(h, device=DEVICE), torch.arange(w, device=DEVICE), indexing="ij")
    u_all, v_all = u_all.reshape(-1), v_all.reshape(-1)
    ray = rays_of(u_all.float(), v_all.float())                          # HW x 3
    off = torch.arange(-(WINDOW // 2), WINDOW // 2 + 1, STEP, device=DEVICE)
    oy, ox = (a.reshape(-1) for a in torch.meshgrid(off, off, indexing="ij"))

    colours = []
    for c in (0, 1):
        idx = torch.nonzero((u_all + v_all) % 2 == c)[:, 0]
        qu = (u_all[idx][:, None] + ox).clamp(0, w - 1)
        qv = (v_all[idx][:, None] + oy).clamp(0, h - 1)
        vals = ref[qv, qu]                                               # N x S
        weight = torch.exp(-(vals - ref.reshape(-1)[idx][:, None]).abs() / SIGMA_COLOUR
                           - torch.sqrt((ox ** 2 + oy ** 2).float()) / SIGMA_SPACE)
        weight = weight / weight.sum(1, keepdim=True)
        centred = vals - (weight * vals).sum(1, keepdim=True)
        colours.append((idx, rays_of(qu.float(), qv.float()), weight, centred, (weight * centred ** 2).sum(1)))

    def cost(c, depth, normal):
        """Matching cost of one plane per pixel of colour c: the mean of the best p.top_k views."""
        idx, q_rays, weight, centred, var = colours[c]
        facing = (normal * ray[idx]).sum(-1)                             # < 0: the plane faces the camera
        q_depth = (depth * facing)[:, None] / (q_rays * normal[:, None]).sum(-1).clamp(max=-1e-4)
        pts = q_rays * q_depth[..., None]                                # N x S x 3 on the plane
        views = []
        for k in range(len(neighbours)):
            q = pts @ T[k, :3, :3].T + T[k, :3, 3]
            z = q[..., 2].clamp_min(1e-3)
            grid = torch.stack([2 * (fx * q[..., 0] / z + cx) / (w - 1) - 1,
                                2 * (fy * q[..., 1] / z + cy) / (h - 1) - 1], -1)
            s = F.grid_sample(src[k:k + 1], grid[None], align_corners=True, padding_mode="border")[0, 0]
            inside = ((grid.abs() <= 1).all(-1) & (q[..., 2] > 0.05)).float()
            s = s - (weight * s).sum(1, keepdim=True)
            ncc = (weight * centred * s).sum(1) / torch.sqrt((var + 1e-5) * ((weight * s ** 2).sum(1) + 1e-5))
            views.append(torch.where((weight * inside).sum(1) > 0.9, 1 - ncc, torch.full_like(ncc, 2.0)))
        best_views = torch.stack(views).topk(min(p.top_k, len(views)), dim=0, largest=False).values.mean(0)
        valid = (depth > p.d_min) & (depth < p.d_max) & (facing < -0.1 * ray[idx].norm(dim=-1))
        return torch.where(valid, best_views, torch.full_like(best_views, 2.0))

    def towards_camera(n, r):
        n = F.normalize(n, dim=-1)
        return torch.where(((n * r).sum(-1) > 0)[:, None], -n, n)

    def random_planes(r):
        inv = rand(len(r)) * (1 / p.d_min - 1 / p.d_max) + 1 / p.d_max
        return 1 / inv, towards_camera(randn(len(r), 3), r)

    depth, normal = random_planes(ray)
    if init is not None:
        start = torch.from_numpy(init).to(DEVICE).reshape(-1)
        has = torch.isfinite(start)
        depth[has] = start[has]
        normal[has] = torch.tensor([0.0, 0.0, -1.0], device=DEVICE)      # the sweep assumed it faces the camera
    best = torch.empty(h * w, device=DEVICE)
    for c in (0, 1):
        idx = colours[c][0]
        best[idx] = cost(c, depth[idx], normal[idx])

    for it in range(p.patchmatch):
        shrink = 0.5 ** it
        for c in (0, 1):
            idx = colours[c][0]
            r = ray[idx]

            def keep_if_better(d, n):
                new = cost(c, d, n)
                better = new < best[idx]
                at = idx[better]
                depth[at], normal[at], best[at] = d[better], n[better], new[better]

            for du, dv in NEAR:                                          # a neighbour's plane, followed to here
                j = (v_all[idx] + dv).clamp(0, h - 1) * w + (u_all[idx] + du).clamp(0, w - 1)
                n_j = normal[j]
                d = depth[j] * (n_j * ray[j]).sum(-1) / (n_j * r).sum(-1).clamp(max=-1e-4)
                keep_if_better(d, n_j)
            keep_if_better(depth[idx] * (1 + (rand(len(idx)) * 2 - 1) * 0.25 * shrink), normal[idx])
            keep_if_better(depth[idx], towards_camera(normal[idx] + randn(len(idx), 3) * 0.7 * shrink, r))
            keep_if_better(*random_planes(r))

    pool = lambda x: F.avg_pool2d(x, 7, stride=1, padding=3, count_include_pad=False)
    x = ref[None, None]
    texture = (pool(x * x) - pool(x) ** 2).clamp_min(0).sqrt().reshape(-1)
    ok = (best < MAX_COST) & (texture > p.min_texture)
    return torch.where(ok, depth, torch.full_like(depth, float("nan"))).reshape(h, w).cpu().numpy()
