#!/usr/bin/env python3
"""Compare the crop registry database with the simulation ground truth.

  python3 validate_run.py --db <workspace>/data/crop_registry/sim/crop_registry.db [--gt <agrobot_gazebo>/worlds/ground_truth.yaml]
                          [--match-radius 0.15] [--json report.json]

Confirmed registry entries are matched one-to-one to ground-truth vegetables (closest pairs first, within
match_radius). Reports:
  recall      matched ground truth / all ground truth (missed vegetables)
  precision   matched confirmed entries / all confirmed entries (duplicates and ghosts)
  RMSE        3D localisation error of the matched pairs (m), plus per-axis bias
  dedup ratio raw localised detections / unique confirmed entries
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sqlite3
import sys

import yaml

from agrobot_navigation.paths import data_dir as ws_data


def default_gt() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("agrobot_gazebo"), "worlds", "ground_truth.yaml")
    except Exception:
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "agrobot_gazebo", "worlds", "ground_truth.yaml")


def evaluate(db_path: str, gt_path: str, match_radius: float) -> dict:
    gt = yaml.safe_load(open(gt_path))["vegetables"]
    db = sqlite3.connect(db_path)
    cols0 = [c[1] for c in db.execute("PRAGMA table_info(vegetables)")]
    rows = db.execute("SELECT id, veg_type, maturity, confidence, map_x, map_y, map_z, obs_count, confirmed, "
                      + ("needs_review" if "needs_review" in cols0 else "0") + " FROM vegetables").fetchall()
    cols = [c[1] for c in db.execute("PRAGMA table_info(vegetables)")]
    review = db.execute("SELECT COUNT(*) FROM vegetables WHERE needs_review = 1").fetchone()[0] \
        if "needs_review" in cols else 0
    raw = db.execute("SELECT value FROM meta WHERE key = 'raw_observations'").fetchone()
    raw = int(raw[0]) if raw else sum(r[7] for r in rows)
    confirmed = [r for r in rows if r[8]]
    pairs = sorted(((math.dist((g["x"], g["y"], g["z"]), r[4:7]), gi, ri)
                    for gi, g in enumerate(gt) for ri, r in enumerate(confirmed)))
    used_g, used_r, matches = set(), set(), []
    for d, gi, ri in pairs:
        if d > match_radius:
            break
        if gi in used_g or ri in used_r:
            continue
        used_g.add(gi)
        used_r.add(ri)
        matches.append((gi, ri, d))
    errs = [(confirmed[ri][4] - gt[gi]["x"], confirmed[ri][5] - gt[gi]["y"], confirmed[ri][6] - gt[gi]["z"])
            for gi, ri, _ in matches]
    n = max(1, len(errs))
    rmse = math.sqrt(sum(ex * ex + ey * ey + ez * ez for ex, ey, ez in errs) / n) if errs else float("nan")
    report = {
        "ground_truth": len(gt), "registry_entries": len(rows), "confirmed": len(confirmed),
        "matched": len(matches),
        "recall": len(matches) / len(gt) if gt else float("nan"),
        "precision": len(matches) / len(confirmed) if confirmed else float("nan"),
        "rmse_m": rmse,
        "bias_m": [sum(e[k] for e in errs) / n for k in range(3)] if errs else None,
        "max_error_m": max((d for *_, d in matches), default=float("nan")),
        "raw_detections": raw,
        "dedup_ratio": raw / len(confirmed) if confirmed else float("nan"),
        "maturity_agreement": (sum(confirmed[ri][2] == gt[gi]["maturity"] for gi, ri, _ in matches) / len(matches)
                               if matches else float("nan")),
        "missed": [dict(id=g["id"], row=g["row"], colour=g["colour"], occluded=g["occluded"])
                   for gi, g in enumerate(gt) if gi not in used_g],
        "unmatched_confirmed": [dict(id=r[0], xyz=[round(v, 3) for v in r[4:7]], obs=r[7])
                                for ri, r in enumerate(confirmed) if ri not in used_r],
        "needs_review": review,
        # missed by the confirmed entries, but the scanner flagged something there (unverified, needs review)
        "flagged_missed": [g["id"] for gi, g in enumerate(gt) if gi not in used_g and any(
            r[9] and math.dist((g["x"], g["y"], g["z"]), r[4:7]) <= match_radius for r in rows)] if review else [],
        "occluded_recall": (sum(gt[gi]["occluded"] for gi in used_g) / max(1, sum(g["occluded"] for g in gt))),
    }
    return report


def print_report(r: dict) -> None:
    print("=" * 64)
    print(" Crop scanner validation")
    print("=" * 64)
    print(f" ground truth vegetables : {r['ground_truth']}")
    print(f" registry entries        : {r['registry_entries']}  (confirmed {r['confirmed']})")
    print(f" 1. recall               : {r['recall'] * 100:5.1f} %  ({r['matched']}/{r['ground_truth']} found; "
          f"half-occluded found {r['occluded_recall'] * 100:.0f} %)")
    print(f"    precision            : {r['precision'] * 100:5.1f} %  ({r['matched']}/{r['confirmed']} confirmed "
          f"entries are real)")
    print(f" 2. 3D localisation RMSE : {r['rmse_m'] * 100:5.1f} cm  (max {r['max_error_m'] * 100:.1f} cm, bias "
          + (", ".join(f"{b * 100:+.1f}" for b in r["bias_m"]) + " cm x/y/z)" if r["bias_m"] else "-)"))
    print(f" 3. deduplication ratio  : {r['dedup_ratio']:5.1f}  ({r['raw_detections']} localised detections -> "
          f"{r['confirmed']} confirmed entries)")
    print(f"    maturity agreement   : {r['maturity_agreement'] * 100:5.1f} %")
    print(f"    flagged for review   : {r['needs_review']}  (the scanner could not verify them: occluded)"
          + (f"; of the missed, flagged: {r['flagged_missed']}" if r["flagged_missed"] else ""))
    if r["missed"]:
        print(f" missed: {r['missed']}")
    if r["unmatched_confirmed"]:
        print(f" duplicates / ghosts: {r['unmatched_confirmed']}")
    print("=" * 64)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--db", default=ws_data("crop_registry", "sim", "crop_registry.db"))
    ap.add_argument("--gt", default=default_gt())
    ap.add_argument("--match-radius", type=float, default=0.15)
    ap.add_argument("--json", default="")
    a = ap.parse_args()
    if not os.path.isfile(a.db):
        print(f"no database at {a.db}", file=sys.stderr)
        return 2
    r = evaluate(a.db, a.gt, a.match_radius)
    print_report(r)
    if a.json:
        with open(a.json, "w") as f:
            json.dump(r, f, indent=2)
    return 0


if __name__ == "__main__":
    sys.exit(main())
