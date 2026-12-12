"""Log-odds voxel grid fused from depth maps with known poses (torch; CUDA if available).

For every valid depth pixel the ray from the camera centre is traced: voxels before the surface get "free" evidence,
the voxel at the surface gets "occupied" evidence (each voxel at most once per frame and kind, so a thick bundle of
rays does not over-count). A voxel is occupied when its log-odds exceed `occ_thresh` and it was hit at least
`min_hits` times (in different frames), which rejects single-frame depth outliers. Optionally nothing below
`floor_z` counts (stereo errors and reflections), nor a camera voxel with fewer than `min_neighbours` occupied voxels
around it.

Lidar returns that a camera frame sees are fused too (integrate_lidar): the lidar measures them far better than the
stereo, so a voxel it hit in `min_hits` frames is occupied whatever the stereo says.
"""
from __future__ import annotations

import numpy as np
import torch

from .mvs import DEVICE, _rays


class VoxelGrid:
    def __init__(self, origin, shape, res: float = 0.02, l_occ: float = 0.85, l_free: float = -0.4,
                 l_min: float = -2.0, l_max: float = 3.5, occ_thresh: float = 0.85, min_hits: int = 2,
                 floor_z: float | None = None, min_neighbours: int = 0):
        self.origin = np.asarray(origin, np.float64)
        self.shape = tuple(int(s) for s in shape)
        self.res = res
        self.l_occ, self.l_free, self.l_min, self.l_max = l_occ, l_free, l_min, l_max
        self.occ_thresh, self.min_hits = occ_thresh, min_hits
        self.floor_z, self.min_neighbours = floor_z, min_neighbours
        n = int(np.prod(self.shape))
        self.logodds = torch.zeros(n, device=DEVICE)
        self.hits = torch.zeros(n, dtype=torch.int16, device=DEVICE)
        self.lidar_hits = torch.zeros(n, dtype=torch.int16, device=DEVICE)
        self.color = None                      # n x 3 running mean RGB (0-255), allocated by the first coloured frame
        self._origin_t = torch.tensor(self.origin, dtype=torch.float32, device=DEVICE)
        self._shape_t = torch.tensor(self.shape, device=DEVICE)

    # ------------------------------------------------------------------ indexing
    def _flat(self, pts: torch.Tensor):
        """World points (N x 3) -> (flat voxel index, inside mask)."""
        ijk = torch.floor((pts - self._origin_t) / self.res).long()
        inside = ((ijk >= 0) & (ijk < self._shape_t)).all(dim=1)
        ijk = ijk.clamp_min(0)
        ijk = torch.minimum(ijk, self._shape_t - 1)
        return (ijk[:, 0] * self.shape[1] + ijk[:, 1]) * self.shape[2] + ijk[:, 2], inside

    # ------------------------------------------------------------------ fusion
    @torch.no_grad()
    def integrate(self, depth: np.ndarray, pose: np.ndarray, K, stride: int = 2, max_range: float = 3.0,
                  rgb: np.ndarray | None = None) -> int:
        """Fuse one depth map (NaN = invalid) taken from `pose` (T_world_optical). Returns the pixels used."""
        h, w = depth.shape
        d = torch.from_numpy(depth).to(DEVICE)
        vv, uu = torch.meshgrid(torch.arange(0, h, stride, device=DEVICE), torch.arange(0, w, stride, device=DEVICE),
                                indexing="ij")
        dd = d[vv, uu].reshape(-1)
        ok = torch.isfinite(dd) & (dd > 0.05) & (dd < max_range)
        if not bool(ok.any()):
            return 0
        fx, fy, cx, cy = K
        rays = torch.stack([(uu.reshape(-1)[ok].float() - cx) / fx, (vv.reshape(-1)[ok].float() - cy) / fy,
                            torch.ones_like(dd[ok])], dim=1)                 # N x 3, z = 1 (camera frame)
        zs = dd[ok]
        T = torch.from_numpy(pose).float().to(DEVICE)
        dirs = rays @ T[:3, :3].T                                            # world directions (z-scaled)
        o = T[:3, 3]
        step = self.res * 0.5
        # samples along each ray from the camera to just before the surface, uniform in the z-depth
        norm = rays.norm(dim=1)
        length = zs * norm                                                   # metric ray length to the surface
        n_s = int(torch.ceil(length.max() / step).item())
        frac = (torch.arange(n_s, device=DEVICE, dtype=torch.float32) * step)[None, :] / length[:, None]   # N x S
        keep = frac < (1.0 - 1.5 * self.res / length[:, None])               # stop 1.5 voxels short of the surface
        pts = o[None, None, :] + frac[..., None] * (zs[:, None, None] * dirs[:, None, :])
        free_idx, inside = self._flat(pts[keep])
        free_idx = torch.unique(free_idx[inside])
        occ_pts = o[None, :] + zs[:, None] * dirs
        occ_flat, inside_o = self._flat(occ_pts)
        occ_idx, inv = torch.unique(occ_flat[inside_o], return_inverse=True)
        self.logodds[free_idx] = (self.logodds[free_idx] + self.l_free).clamp(self.l_min, self.l_max)
        self.logodds[occ_idx] = (self.logodds[occ_idx] + self.l_occ).clamp(self.l_min, self.l_max)
        self.hits[occ_idx] += 1
        if rgb is not None:
            c = torch.from_numpy(np.ascontiguousarray(rgb)).to(DEVICE)[vv, uu].reshape(-1, 3)[ok][inside_o].float()
            self._blend_color(occ_idx, inv, c)
        return int(ok.sum())

    @torch.no_grad()
    def integrate_lidar(self, pts: np.ndarray, pose: np.ndarray, K, rgb: np.ndarray, max_range: float = 3.0) -> int:
        """Fuse the lidar returns this camera frame sees: the world points `pts` (N x 3) that project into the image
        `rgb` taken from `pose`, which colours them. Occupied evidence only, no free-space carving: the camera looks
        down on the lidar plane, so its ray to a return may pass through something the lidar saw under. Returns the
        points used."""
        fx, fy, cx, cy = K
        h, w = rgb.shape[:2]
        pc = (pts - pose[:3, 3]) @ pose[:3, :3]                              # world -> camera
        front = (pc[:, 2] > 0.1) & (pc[:, 2] < max_range)
        pts, pc = pts[front], pc[front]
        u = np.round(pc[:, 0] / pc[:, 2] * fx + cx).astype(int)
        v = np.round(pc[:, 1] / pc[:, 2] * fy + cy).astype(int)
        seen = (u >= 0) & (u < w) & (v >= 0) & (v < h)
        flat, inside = self._flat(torch.as_tensor(pts[seen], dtype=torch.float32, device=DEVICE))
        if not bool(inside.any()):
            return 0
        idx, inv = torch.unique(flat[inside], return_inverse=True)
        self.lidar_hits[idx] += 1
        c = torch.as_tensor(rgb[v[seen], u[seen]], device=DEVICE)[inside].float()
        self._blend_color(idx, inv, c)
        return int(inside.sum())

    def _blend_color(self, idx: torch.Tensor, inv: torch.Tensor, c: torch.Tensor) -> None:
        """Average this frame's colours `c` per voxel (idx[inv]) and fold them into the running mean."""
        if self.color is None:
            self.color = torch.zeros((self.logodds.numel(), 3), dtype=torch.float16, device=DEVICE)
        mean = torch.zeros((len(idx), 3), device=DEVICE).index_add_(0, inv, c) \
            / torch.bincount(inv, minlength=len(idx))[:, None]
        old = self.color[idx].float()
        n = (self.hits[idx] + self.lidar_hits[idx]).float()[:, None]
        self.color[idx] = (old + (mean - old) / n).half()

    # ------------------------------------------------------------------ results
    def _occupied_flat(self) -> torch.Tensor:
        stereo = (self.logodds > self.occ_thresh) & (self.hits >= self.min_hits)
        lidar = self.lidar_hits >= self.min_hits
        if self.floor_z is not None:
            iz = torch.arange(self.logodds.numel(), device=DEVICE) % self.shape[2]
            above = float(self.origin[2]) + (iz + 0.5) * self.res > self.floor_z
            stereo, lidar = stereo & above, lidar & above
        if self.min_neighbours:
            occ = (stereo | lidar).reshape(self.shape).float()
            kernel = torch.ones((1, 1, 3, 3, 3), device=DEVICE)
            near = torch.nn.functional.conv3d(occ[None, None], kernel, padding=1)[0, 0] - occ
            stereo = stereo & (near.reshape(-1) >= self.min_neighbours)
        return torch.nonzero(stereo | lidar)[:, 0]

    def occupied_colors(self) -> np.ndarray | None:
        """(N x 3) uint8 RGB of the occupied voxels, in the order of occupied_indices(); None without colour."""
        if self.color is None:
            return None
        return self.color[self._occupied_flat()].float().round().clamp(0, 255).byte().cpu().numpy()

    def occupied_indices(self) -> np.ndarray:
        """(N x 3) integer voxel indices of the occupied voxels."""
        flat = self._occupied_flat().cpu().numpy()
        nz, ny = self.shape[2], self.shape[1]
        return np.stack([flat // (ny * nz), (flat // nz) % ny, flat % nz], axis=1).astype(np.int32)

    def occupied_points(self) -> np.ndarray:
        """(N x 3) world-frame centres of the occupied voxels."""
        return self.origin + (self.occupied_indices() + 0.5) * self.res

    def observed_fraction(self) -> float:
        return float((self.logodds.abs() > 1e-6).float().mean())

    def save(self, path: str, extra: dict | None = None) -> None:
        rgb = self.occupied_colors()
        np.savez_compressed(path, occ=self.occupied_indices().astype(np.uint16), origin=self.origin, res=self.res,
                            shape=np.array(self.shape), **({"rgb": rgb} if rgb is not None else {}), **(extra or {}))


def load_map(path: str) -> tuple[np.ndarray, float, np.ndarray]:
    """(world points of the occupied voxels, resolution, grid origin) from a saved voxels.npz."""
    z = np.load(path)
    res = float(z["res"])
    origin = z["origin"]
    return origin + (z["occ"].astype(np.float64) + 0.5) * res, res, origin


def bounds_from_depths(frames, K, margin: float = 0.15, stride: int = 8, max_range: float = 3.0):
    """(min corner, max corner) of all back-projected valid depth points over the keyframes, plus margin."""
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    fx, fy, cx, cy = K
    for f in frames:
        if f.lidar is not None:
            near = f.lidar[np.linalg.norm(f.lidar - f.pose[:3, 3], axis=1) < max_range]
            if len(near):
                lo, hi = np.minimum(lo, near.min(axis=0)), np.maximum(hi, near.max(axis=0))
        if f.depth is None:
            continue
        v, u = np.mgrid[0:f.depth.shape[0]:stride, 0:f.depth.shape[1]:stride]
        z = f.depth[::stride, ::stride]
        ok = np.isfinite(z) & (z < max_range)
        if not ok.any():
            continue
        p = np.stack([(u[ok] - cx) / fx * z[ok], (v[ok] - cy) / fy * z[ok], z[ok]], axis=1)
        pw = p @ f.pose[:3, :3].T + f.pose[:3, 3]
        lo, hi = np.minimum(lo, pw.min(axis=0)), np.maximum(hi, pw.max(axis=0))
        lo, hi = np.minimum(lo, f.pose[:3, 3]), np.maximum(hi, f.pose[:3, 3])
    if not (np.isfinite(lo).all() and np.isfinite(hi).all()):
        raise ValueError('bounds_from_depths: no valid depth or lidar points in any keyframe')
    return lo - margin, hi + margin
