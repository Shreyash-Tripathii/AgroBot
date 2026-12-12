"""Score a voxel map against the simulation's ground-truth solids (agrobot_gazebo/worlds/gt_geometry.yaml).

Ground truth is sampled as surface points (box faces, cylinder sides and caps, ellipsoid surfaces) with outward
normals. Metrics:
  accuracy      map voxel centres -> nearest GT surface point (mean / median, % within 3 and 5 cm)
  completeness  GT surface points -> nearest map voxel centre, over the surface the camera can see: samples whose
                normal faces the lane (|y| > lane_margin objects look toward y = 0) and that lie inside the mapped
                region and below `z_max`; the share within 5 cm
  iou_2d        height-band (z in [z_lo, z_hi]) obstacle footprints: GT vs map on the same 5 cm grid
"""
from __future__ import annotations

import numpy as np
import yaml
from scipy.spatial import cKDTree

from .consumers import height_band_grid


def rot_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _sphere_dirs(n: int) -> np.ndarray:
    i = np.arange(n) + 0.5
    phi, theta = np.arccos(1 - 2 * i / n), np.pi * (1 + 5 ** 0.5) * i
    return np.stack([np.cos(theta) * np.sin(phi), np.sin(theta) * np.sin(phi), np.cos(phi)], axis=1)


def sample_solid(s: dict, spacing: float = 0.01) -> tuple[np.ndarray, np.ndarray]:
    """(points, outward normals) on the surface of one solid, in world coordinates."""
    R = rot_rpy(*s["rpy"])
    pos = np.array(s["pos"])
    kind, size = s["kind"], s["size"]
    if kind == "box":
        pts, nrm = [], []
        half = np.array(size) / 2
        for ax in range(3):
            a, b = [k for k in range(3) if k != ax]
            ga = np.arange(-half[a], half[a] + 1e-9, spacing)
            gb = np.arange(-half[b], half[b] + 1e-9, spacing)
            A, B = np.meshgrid(ga, gb)
            for sign in (-1, 1):
                p = np.zeros((A.size, 3))
                p[:, a], p[:, b], p[:, ax] = A.ravel(), B.ravel(), sign * half[ax]
                n = np.zeros(3)
                n[ax] = sign
                pts.append(p)
                nrm.append(np.tile(n, (len(p), 1)))
        p, n = np.concatenate(pts), np.concatenate(nrm)
    elif kind == "cylinder":
        r, h = size
        th = np.arange(0, 2 * np.pi, spacing / max(r, 1e-3))
        zz = np.arange(-h / 2, h / 2 + 1e-9, spacing)
        T, Z = np.meshgrid(th, zz)
        side = np.stack([r * np.cos(T).ravel(), r * np.sin(T).ravel(), Z.ravel()], axis=1)
        side_n = np.stack([np.cos(T).ravel(), np.sin(T).ravel(), np.zeros(T.size)], axis=1)
        gr = np.arange(0, r + 1e-9, spacing)
        Rr, T2 = np.meshgrid(gr, th)
        cap = np.stack([(Rr * np.cos(T2)).ravel(), (Rr * np.sin(T2)).ravel()], axis=1)
        top = np.column_stack([cap, np.full(len(cap), h / 2)])
        bot = np.column_stack([cap, np.full(len(cap), -h / 2)])
        p = np.concatenate([side, top, bot])
        n = np.concatenate([side_n, np.tile([0, 0, 1.0], (len(top), 1)), np.tile([0, 0, -1.0], (len(bot), 1))])
    elif kind == "ellipsoid":
        rx, ry, rz = size
        area = 4 * np.pi * ((rx * ry) ** 1.6 + (rx * rz) ** 1.6 + (ry * rz) ** 1.6) ** (1 / 1.6) / 3 ** (1 / 1.6)
        d = _sphere_dirs(int(max(40, area / spacing ** 2)))
        p = d * np.array([rx, ry, rz])
        n = d / np.array([rx, ry, rz])
        n /= np.linalg.norm(n, axis=1, keepdims=True)
    else:
        raise ValueError(kind)
    return p @ R.T + pos, n @ R.T


def load_gt(path: str, spacing: float = 0.01):
    solids = yaml.safe_load(open(path))["solids"]
    pts, nrm, grp = [], [], []
    for s in solids:
        p, n = sample_solid(s, spacing)
        pts.append(p)
        nrm.append(n)
        grp += [s["group"]] * len(p)
    return np.concatenate(pts), np.concatenate(nrm), np.array(grp)


def evaluate(map_pts: np.ndarray, gt_pts: np.ndarray, gt_nrm: np.ndarray, gt_grp: np.ndarray, res: float,
             lo: np.ndarray, hi: np.ndarray, lane_margin: float = 0.2, z_max: float = 1.0, z_lo: float = 0.05,
             z_hi: float = 0.45, groups: tuple | None = None) -> dict:
    """lo / hi: bounds of the mapped region (the grid). groups: restrict the GT to these groups (default: all)."""
    keep = np.ones(len(gt_pts), bool) if groups is None else np.isin(gt_grp, groups)
    gp, gn, gg = gt_pts[keep], gt_nrm[keep], gt_grp[keep]
    inside = ((gp >= lo - 1e-9) & (gp <= hi + 1e-9)).all(axis=1) & (gp[:, 2] < z_max)
    gp, gn, gg = gp[inside], gn[inside], gg[inside]
    toward_lane = np.where(np.abs(gp[:, 1:2]) > lane_margin, -np.sign(gp[:, 1:2]) * gn[:, 1:2], 1.0)[:, 0] > 0.2
    visible = toward_lane | (gg == "ground")
    out = {"map_voxels": int(len(map_pts)), "gt_visible_samples": int(visible.sum())}
    tree_gt = cKDTree(gt_pts[keep][((gt_pts[keep] >= lo - 0.05) & (gt_pts[keep] <= hi + 0.05)).all(axis=1)])
    d_map = tree_gt.query(map_pts)[0] if len(map_pts) else np.array([np.nan])
    out["accuracy_mean_cm"] = float(np.mean(d_map) * 100)
    out["accuracy_median_cm"] = float(np.median(d_map) * 100)
    out["precision_3cm"] = float(np.mean(d_map < 0.03))
    out["precision_5cm"] = float(np.mean(d_map < 0.05))
    tree_map = cKDTree(map_pts) if len(map_pts) else None
    d_gt = tree_map.query(gp[visible])[0] if tree_map is not None else np.full(int(visible.sum()), np.inf)
    out["completeness_5cm"] = float(np.mean(d_gt < 0.05))
    out["completeness_3cm"] = float(np.mean(d_gt < 0.03))
    per_group = {}
    for g in np.unique(gg[visible]):
        m = gg[visible] == g
        per_group[str(g)] = round(float(np.mean(d_gt[m] < 0.05)), 3)
    out["completeness_5cm_by_group"] = per_group
    # 2D obstacle footprints in the robot's height band
    def band(points):
        occ = np.floor((points - lo) / res).astype(int)
        return height_band_grid(occ, lo, res, z_lo, z_hi, grid_res=0.05, extent=(lo[0], lo[1], hi[0], hi[1]))
    gm = gp[(gp[:, 2] >= z_lo) & (gp[:, 2] <= z_hi)] if groups is None else gp
    a, b = band(map_pts), band(gm)
    inter = int(((a.data == 100) & (b.data == 100)).sum())
    union = int(((a.data == 100) | (b.data == 100)).sum())
    out["iou_2d_band"] = inter / union if union else float("nan")
    out["band_cells_map"] = int((a.data == 100).sum())
    out["band_cells_gt"] = int((b.data == 100).sum())
    return out
