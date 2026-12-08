"""Pure functions the consumers of the voxel map use (no ROS): 2D obstacle grid for Nav2, boxes for MoveIt."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class Grid2D:
    data: np.ndarray        # int8, row-major (row = y), 0 free / 100 occupied / -1 unknown
    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float


def height_band_grid(occ: np.ndarray, origin, res: float, z_lo: float, z_hi: float, grid_res: float = 0.05,
                     extent: tuple | None = None, unknown: bool = False, size_cells: tuple | None = None) -> Grid2D:
    """Project the occupied voxels (integer indices, grid `origin` / `res`) whose centre height is within
    [z_lo, z_hi] onto a 2D grid: 100 where any such voxel is, else 0 (or -1 with unknown=True).
    extent = (x_min, y_min, x_max, y_max) in the map frame; default = bounds of the voxels. size_cells = (width,
    height) forces the exact grid size (to match another grid, e.g. /map: a StaticLayer resizes the costmap otherwise)."""
    pts = np.asarray(origin) + (np.asarray(occ, dtype=np.float64) + 0.5) * res
    band = pts[(pts[:, 2] >= z_lo) & (pts[:, 2] <= z_hi)]
    if extent is None:
        base = pts if len(pts) else np.zeros((1, 3))
        extent = (base[:, 0].min() - 0.5, base[:, 1].min() - 0.5, base[:, 0].max() + 0.5, base[:, 1].max() + 0.5)
    x0, y0, x1, y1 = extent
    w, h = size_cells if size_cells else (int(np.ceil((x1 - x0) / grid_res)), int(np.ceil((y1 - y0) / grid_res)))
    data = np.full(w * h, -1 if unknown else 0, np.int8)
    if len(band):
        cx = np.floor((band[:, 0] - x0) / grid_res).astype(int)
        cy = np.floor((band[:, 1] - y0) / grid_res).astype(int)
        ok = (cx >= 0) & (cx < w) & (cy >= 0) & (cy < h)
        data[cy[ok] * w + cx[ok]] = 100
    return Grid2D(data, w, h, grid_res, x0, y0)


def merge_boxes(occ: np.ndarray) -> list[tuple]:
    """Greedy cover of occupied voxels by axis-aligned boxes (i0, j0, k0, i1, j1, k1), upper bounds exclusive:
    grow each seed along x, then y, then z while the whole slab is occupied and unused."""
    cells = {tuple(c) for c in np.asarray(occ, dtype=np.int64).tolist()}
    boxes = []
    for seed in sorted(cells):
        if seed not in cells:
            continue
        i0, j0, k0 = seed
        i1 = i0 + 1
        while (i1, j0, k0) in cells:
            i1 += 1
        j1 = j0 + 1
        while all((i, j1, k0) in cells for i in range(i0, i1)):
            j1 += 1
        k1 = k0 + 1
        while all((i, j, k1) in cells for i in range(i0, i1) for j in range(j0, j1)):
            k1 += 1
        for i in range(i0, i1):
            for j in range(j0, j1):
                for k in range(k0, k1):
                    cells.discard((i, j, k))
        boxes.append((i0, j0, k0, i1, j1, k1))
    return boxes
