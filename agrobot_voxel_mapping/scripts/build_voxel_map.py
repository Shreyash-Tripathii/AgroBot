#!/usr/bin/env python3
"""Build the 3D voxel map from a survey bag (offline, on the PC).

  ros2 run agrobot_voxel_mapping build_voxel_map.py <bag> [--out DIR] [--poses tf|gt] [--res 0.02]

Writes DIR/voxels.npz (occupied voxel indices + grid), DIR/cloud.ply (voxel centres), DIR/build_report.json.
"""
import argparse
import json
import os
import time

import numpy as np

from agrobot_voxel_mapping.bag_io import load_survey
from agrobot_voxel_mapping.mvs import DEVICE, MvsParams, estimate_all
from agrobot_voxel_mapping.voxel_grid import VoxelGrid, bounds_from_depths


def write_ply(path: str, pts: np.ndarray) -> None:
    with open(path, "w") as f:
        f.write(f"ply\nformat ascii 1.0\nelement vertex {len(pts)}\nproperty float x\nproperty float y\n"
                f"property float z\nend_header\n")
        np.savetxt(f, pts, fmt="%.4f")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag")
    ap.add_argument("--out", default="")
    ap.add_argument("--poses", choices=("tf", "gt"), default="tf", help="camera poses from TF (EMRA) or sim ground truth")
    ap.add_argument("--width", type=int, default=320)
    ap.add_argument("--height", type=int, default=240)
    ap.add_argument("--res", type=float, default=0.02, help="voxel size (m)")
    ap.add_argument("--min-depth", type=float, default=0.2)
    ap.add_argument("--max-depth", type=float, default=2.0)
    ap.add_argument("--planes", type=int, default=96)
    ap.add_argument("--neighbours", type=int, default=4)
    ap.add_argument("--min-baseline", type=float, default=0.03, help="keyframe spacing / smallest stereo baseline (m)")
    ap.add_argument("--max-baseline", type=float, default=0.15)
    ap.add_argument("--max-keyframes", type=int, default=600)
    ap.add_argument("--stride", type=int, default=2, help="pixel subsampling when fusing")
    a = ap.parse_args()
    out = a.out or os.path.join(os.path.dirname(os.path.abspath(a.bag)), "voxel_map_" + os.path.basename(a.bag.rstrip("/")))
    os.makedirs(out, exist_ok=True)
    t0 = time.time()
    print(f"device: {DEVICE}")
    survey = load_survey(a.bag, poses=a.poses, size=(a.width, a.height), min_baseline=a.min_baseline,
                         max_keyframes=a.max_keyframes)
    p = MvsParams(d_min=a.min_depth, d_max=a.max_depth, planes=a.planes)
    stats = estimate_all(survey.frames, survey.K, p, a.neighbours, a.min_baseline, a.max_baseline,
                         progress=lambda i, n: print(f"\r depth {i}/{n}", end="", flush=True))
    print()
    lo, hi = bounds_from_depths(survey.frames, survey.K, max_range=a.max_depth + 0.5)
    shape = np.ceil((hi - lo) / a.res).astype(int)
    print(f"grid {tuple(shape)} voxels of {a.res} m, bounds {np.round(lo, 2)} .. {np.round(hi, 2)}")
    grid = VoxelGrid(lo, shape, a.res)
    used = 0
    for f in survey.frames:
        if f.depth is not None:
            used += grid.integrate(f.depth, f.pose, survey.K, stride=a.stride, max_range=a.max_depth + 0.5)
    pts = grid.occupied_points()
    grid.save(os.path.join(out, "voxels.npz"), extra={"poses": a.poses})
    write_ply(os.path.join(out, "cloud.ply"), pts)
    report = dict(survey.stats, **stats, poses=a.poses, resolution=a.res, grid_shape=[int(s) for s in shape],
                  occupied_voxels=int(len(pts)), observed_fraction=grid.observed_fraction(), pixels_fused=used,
                  seconds=round(time.time() - t0, 1))
    json.dump(report, open(os.path.join(out, "build_report.json"), "w"), indent=2)
    print(json.dumps(report, indent=2))
    print(f"map: {os.path.join(out, 'voxels.npz')}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
