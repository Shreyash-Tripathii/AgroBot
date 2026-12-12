"""Where a camera ray meets the 3D voxel map (numpy only: runs on the RPis).

The occupied voxels of a voxels.npz are kept as a sorted array of flat indices, so memory does not depend on the
size of the field. A ray is sampled every half voxel; its first occupied voxel above `ground_z` is the surface it
sees (soil below `ground_z` means the ray went through a hole in the reconstruction: no hit).
"""
from __future__ import annotations

import os

import numpy as np


class VoxelMap:
    def __init__(self, occ: np.ndarray, origin, res: float, shape) -> None:
        self.origin = np.asarray(origin, np.float64)
        self.res = float(res)
        self.shape = np.asarray(shape, np.int64)
        occ = np.asarray(occ, np.int64).reshape(-1, 3)
        self.flat = np.unique((occ[:, 0] * self.shape[1] + occ[:, 1]) * self.shape[2] + occ[:, 2])

    @staticmethod
    def load(path: str) -> "VoxelMap":
        if os.path.isdir(path):
            path = os.path.join(path, "voxels.npz")
        z = np.load(path)
        return VoxelMap(z["occ"], z["origin"], float(z["res"]), z["shape"])

    def __len__(self) -> int:
        return len(self.flat)

    def surface_hits(self, origin, rays, d_max: float, ground_z: float, d_min: float = 0.15) -> list:
        """Per ray, the distances where it enters an occupied voxel above ground_z (every surface it crosses)."""
        rays = np.atleast_2d(np.asarray(rays, np.float64))
        t = np.arange(d_min, d_max, self.res / 2)
        pts = np.asarray(origin, np.float64)[None, None, :] + t[None, :, None] * rays[:, None, :]   # N x S x 3
        ijk = np.floor((pts - self.origin) / self.res).astype(np.int64)
        inside = ((ijk >= 0) & (ijk < self.shape)).all(axis=2) & (pts[..., 2] >= ground_z)
        flat = (ijk[..., 0] * self.shape[1] + ijk[..., 1]) * self.shape[2] + ijk[..., 2]
        pos = np.clip(np.searchsorted(self.flat, flat), 0, max(len(self.flat) - 1, 0))
        hit = inside & (self.flat[pos] == flat) if len(self.flat) else np.zeros_like(inside)
        enter = hit & ~np.concatenate([np.zeros((len(rays), 1), bool), hit[:, :-1]], axis=1)
        return [t[e] for e in enter]

    def first_hits(self, origin, rays, d_max: float, ground_z: float, d_min: float = 0.15) -> np.ndarray:
        """Distance along each ray (unit vectors, N x 3) to its first occupied voxel above ground_z; NaN = none."""
        return np.array([h[0] if len(h) else np.nan for h in self.surface_hits(origin, rays, d_max, ground_z, d_min)])

    def locate(self, origin, rays, centre_ray, d_max: float, fruit_radius: float, ground_z: float,
               d_expected: float | None = None, near: float = 2.0, far: float = 1.5):
        """Fruit centre: median surface distance of `rays` (a few rays over the box) + fruit_radius, along the
        centre ray. Each ray takes the FIRST surface it crosses inside [d_expected / near, d_expected * far]
        (d_expected from the box size; none = the first surface at all): a ray that misses a fruit absent from the
        map cannot land on the bed / soil far behind it, and a partly hidden fruit (smaller box, d_expected too far)
        still keeps its near surface. Taking the surface NEAREST d_expected instead was tried: the box width of partial
        views is noisy, the sightings scattered and the registry counted duplicates. None when nothing fits."""
        d = []
        for h in self.surface_hits(origin, rays, d_max, ground_z):
            if d_expected is not None:
                h = h[(h >= d_expected / near) & (h <= d_expected * far)]
            if len(h):
                d.append(h[0])
        d = np.asarray(d)
        if not len(d):
            return None
        c = np.asarray(centre_ray, np.float64)
        return np.asarray(origin, np.float64) + (float(np.median(d)) + fruit_radius) * c / np.linalg.norm(c)
