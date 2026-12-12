#!/usr/bin/env python3
"""Score a voxel map against the simulation ground truth.

  ros2 run agrobot_vegetable_scanner evaluate_map.py <map dir or voxels.npz> [--gt .../worlds/gt_geometry.yaml]
"""
import argparse
import json
import os

import numpy as np

from agrobot_vegetable_scanner.voxel.gt_eval import evaluate, load_gt
from agrobot_vegetable_scanner.voxel.voxel_grid import load_map


def default_gt() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("agrobot_vegetable_scanner"), "worlds", "gt_geometry.yaml")
    except Exception:
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "agrobot_vegetable_scanner",
                            "worlds", "gt_geometry.yaml")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("map")
    ap.add_argument("--gt", default=default_gt())
    ap.add_argument("--json", default="")
    a = ap.parse_args()
    path = os.path.join(a.map, "voxels.npz") if os.path.isdir(a.map) else a.map
    pts, res, origin = load_map(path)
    z = np.load(path)
    lo, hi = origin, origin + z["shape"] * res
    gt = load_gt(a.gt)
    r = evaluate(pts, *gt, res=res, lo=lo, hi=hi)
    print("=" * 66)
    print(f" 3D map vs ground truth   ({path}, poses = {str(z['poses']) if 'poses' in z.files else '?'})")
    print("=" * 66)
    print(f" map voxels {r['map_voxels']} ({res * 100:.0f} cm),   GT surface samples seen from the lane {r['gt_visible_samples']}")
    print(f" accuracy      mean {r['accuracy_mean_cm']:.1f} cm, median {r['accuracy_median_cm']:.1f} cm; "
          f"within 3 cm {r['precision_3cm'] * 100:.0f} %, within 5 cm {r['precision_5cm'] * 100:.0f} %")
    print(f" completeness  {r['completeness_5cm'] * 100:.0f} % of the lane-facing GT surface within 5 cm "
          f"({r['completeness_3cm'] * 100:.0f} % within 3 cm)")
    print(f"   by object   {r['completeness_5cm_by_group']}")
    print(f" 2D band IoU   {r['iou_2d_band']:.2f}   (cells: map {r['band_cells_map']}, GT {r['band_cells_gt']})")
    print("=" * 66)
    if a.json:
        json.dump(r, open(a.json, "w"), indent=2)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
