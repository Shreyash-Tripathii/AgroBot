#!/usr/bin/env python3
"""Build the 3D voxel map from a survey bag (offline, on the PC).

  ros2 run agrobot_vegetable_scanner build_voxel_map.py [<survey dir or bag>] [--out DIR] [--poses auto|tf|relocalize|gt]

No argument: the newest `<map name>_3d/` survey beside the maps (recorded by `mapping record:=true`); the result goes
into that same directory.

Camera poses (--poses): `tf` = as recorded (slam_toolbox / localizer map -> odom at the time); `relocalize` = the bag
replayed against the final saved map with the EMRA localizer (relocalize.py), which removes slam_toolbox's loop-closure
jumps (frames before a closure keep the old map -> odom in the bag); `auto` (default) = `relocalize` if the recorded
map -> odom jumps (>= --jump-cm / --jump-deg), else `tf`; `gt` = simulation ground truth.

Those poses are then refined from the images (refine.py: the real camera is a few degrees from where TF puts it; not
for `gt`, off with --no-refine), depth comes from plane-sweep stereo smoothed by semi-global matching, and the voxels
are cleaned (nothing below --floor-z, no stray blobs or isolated voxels).

Writes DIR/voxels.npz (occupied voxel indices + grid), DIR/cloud.ply (voxel centres), DIR/build_report.json.
"""
import argparse
import json
import os
import time

import numpy as np

from agrobot_vegetable_scanner.voxel.bag_io import detect_jumps, load_survey
from agrobot_vegetable_scanner.voxel.refine import refine_poses
from agrobot_vegetable_scanner.voxel.survey import latest_survey
from agrobot_vegetable_scanner.voxel.mvs import DEVICE, MvsParams, estimate_all
from agrobot_vegetable_scanner.voxel.voxel_grid import VoxelGrid, bounds_from_depths


def write_ply(path: str, pts: np.ndarray, rgb: np.ndarray | None = None) -> None:
    col = "property uchar red\nproperty uchar green\nproperty uchar blue\n" if rgb is not None else ""
    with open(path, "w") as f:
        f.write(f"ply\nformat ascii 1.0\nelement vertex {len(pts)}\nproperty float x\nproperty float y\n"
                f"property float z\n{col}end_header\n")
        if rgb is None:
            np.savetxt(f, pts, fmt="%.4f")
        else:
            np.savetxt(f, np.hstack([pts, rgb]), fmt="%.4f %.4f %.4f %d %d %d")


def choose_poses(a, survey_dir: str, out: str) -> tuple:
    """(poses mode, re-localised poses or None, report entries)."""
    jumps = detect_jumps(a.bag, min_xy=a.jump_cm / 100, min_deg=a.jump_deg)
    extra = {"map_odom_jumps": len(jumps),
             "map_odom_jump_max_cm": round(max((j[1] for j in jumps), default=0.0) * 100, 1),
             "map_odom_jump_max_deg": round(max((j[2] for j in jumps), default=0.0), 2)}
    print(f"recorded map->odom: {len(jumps)} jump(s)" + (f", largest {extra['map_odom_jump_max_cm']} cm / "
                                                        f"{extra['map_odom_jump_max_deg']} deg" if jumps else ""))
    mode = a.poses
    if mode == "auto":
        mode = "relocalize" if jumps else "tf"
    if mode != "relocalize":
        return mode, None, extra
    from ament_index_python.packages import get_package_share_directory
    from agrobot_vegetable_scanner.voxel.relocalize import load_poses, relocalize
    csv = os.path.join(out, "relocalized_poses.csv")
    try:
        if os.path.isfile(csv) and not a.redo_relocalize:
            print(f"relocalize: reusing {csv} (--redo-relocalize to run it again)")
            reloc, rstats = load_poses(csv), {}
        else:
            map_yaml = os.path.expanduser(a.map) or (survey_dir[:-3] + ".yaml" if survey_dir.endswith("_3d") else "")
            if not os.path.isfile(map_yaml):
                raise RuntimeError(f"map yaml not found: '{map_yaml}' (pass --map)")
            params = os.path.join(survey_dir, "params", "nav2_params_emra.yaml")
            if not os.path.isfile(params):          # survey made with the DWB stack: use the EMRA stack's file
                params = os.path.join(get_package_share_directory("agrobot_navigation"), "config",
                                      "nav2_params_emra.yaml")
            reloc, rstats = relocalize(a.bag, map_yaml, params, csv, rate=a.relocalize_rate)
    except RuntimeError as e:
        if a.poses == "relocalize":
            raise SystemExit(f"relocalize failed: {e}")
        print(f"WARNING relocalize failed ({e}): using the recorded poses, loop-closure jumps are NOT corrected")
        return "tf", None, dict(extra, relocalize_error=str(e))
    return "relocalize", reloc, dict(extra, **rstats)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag", nargs="?", default="", help="survey dir (<map>_3d), a bag, or empty = the newest survey")
    ap.add_argument("--out", default="")
    ap.add_argument("--poses", choices=("auto", "tf", "relocalize", "gt"), default="auto",
                    help="auto: relocalize if the recorded map->odom jumps (slam loop closure), else tf; gt = sim truth")
    ap.add_argument("--map", default="", help="map yaml for --poses relocalize (default: <survey dir minus _3d>.yaml)")
    ap.add_argument("--jump-cm", type=float, default=3.0, help="map->odom step that counts as a jump (cm)")
    ap.add_argument("--jump-deg", type=float, default=0.5, help="map->odom step that counts as a jump (deg)")
    ap.add_argument("--relocalize-rate", type=float, default=1.0, help="bag replay speed for the re-localisation")
    ap.add_argument("--redo-relocalize", action="store_true", help="ignore a saved relocalized_poses.csv")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=360)
    ap.add_argument("--no-refine", action="store_true", help="use the recorded poses as they are")
    ap.add_argument("--patchmatch", type=int, default=0,
                    help="PatchMatch iterations: refine the depth with tilted planes (better on rods and angled "
                         "surfaces, several times slower); 0 = off")
    ap.add_argument("--floor-z", type=float, default=-0.03, help="no voxels below this height in the map frame (m)")
    ap.add_argument("--res", type=float, default=0.02, help="voxel size (m)")
    ap.add_argument("--min-depth", type=float, default=0.2)
    ap.add_argument("--max-depth", type=float, default=3.0)
    ap.add_argument("--planes", type=int, default=96)
    ap.add_argument("--neighbours", type=int, default=4)
    ap.add_argument("--check-neighbours", type=int, default=16, help="neighbouring depth maps each depth is checked against")
    ap.add_argument("--agree", type=int, default=3, help="how many of them must agree with a depth to keep it")
    ap.add_argument("--keyframe-spacing", type=float, default=0.015, help="camera travel between keyframes (m)")
    ap.add_argument("--min-baseline", type=float, default=0.08,
                    help="smallest stereo baseline (m); wider is more precise")
    ap.add_argument("--max-baseline", type=float, default=0.25)
    ap.add_argument("--max-keyframes", type=int, default=2000)
    ap.add_argument("--stride", type=int, default=2, help="pixel subsampling when fusing")
    a = ap.parse_args()
    a.bag = os.path.expanduser(a.bag) or latest_survey()
    if not a.bag:
        raise SystemExit("no survey found: run autonomy_emra.launch.py mode:=mapping record:=true first")
    survey_dir = ""
    if os.path.isdir(os.path.join(a.bag, "bag")):          # a <map>_3d survey directory: build into it
        survey_dir = os.path.abspath(a.bag.rstrip("/"))
        out_default, a.bag = survey_dir, os.path.join(survey_dir, "bag")
    else:
        out_default = os.path.join(os.path.dirname(os.path.abspath(a.bag)), "voxel_map_" + os.path.basename(a.bag.rstrip("/")))
    print(f"survey: {a.bag}")
    out = a.out or out_default
    os.makedirs(out, exist_ok=True)
    t0 = time.time()
    print(f"device: {DEVICE}")
    poses, reloc, extra = choose_poses(a, survey_dir, out)
    survey = load_survey(a.bag, poses=poses, size=(a.width, a.height), min_baseline=a.keyframe_spacing,
                         max_keyframes=a.max_keyframes, reloc_poses=reloc)
    if len(survey.frames) >= a.max_keyframes:
        print(f"WARNING keyframe limit ({a.max_keyframes}) reached: the end of the recording is NOT used; "
              f"raise --keyframe-spacing or --max-keyframes")
    if len(survey.frames) < 2:
        raise SystemExit(f"only {len(survey.frames)} keyframe(s): drive the robot (>= 10 cm) while recording")
    if poses != "gt" and not a.no_refine:
        survey.K, refined = refine_poses(survey.frames, survey.K)
        extra.update(refined)
    # semi-global matching: smooth surfaces (walls, floor) get depth too, so the per-pixel thresholds can be loose
    p = MvsParams(d_min=a.min_depth, d_max=a.max_depth, planes=a.planes, sgm_p1=0.08, sgm_p2=0.5, min_zncc=0.4,
                  min_margin=0.02, min_texture=0.006, speckle=round(a.width * a.height * 0.0008),
                  patchmatch=a.patchmatch, min_consistent=a.agree)
    stats = estimate_all(survey.frames, survey.K, p, a.neighbours, a.min_baseline, a.max_baseline,
                         progress=lambda i, n: print(f"\r depth {i}/{n}", end="", flush=True),
                         n_check=a.check_neighbours)
    print()
    lo, hi = bounds_from_depths(survey.frames, survey.K, max_range=a.max_depth + 0.5)
    shape = np.ceil((hi - lo) / a.res).astype(int)
    print(f"grid {tuple(shape)} voxels of {a.res} m, bounds {np.round(lo, 2)} .. {np.round(hi, 2)}")
    grid = VoxelGrid(lo, shape, a.res, floor_z=a.floor_z, min_neighbours=3)
    used = 0
    for f in survey.frames:
        if f.depth is not None:
            used += grid.integrate(f.depth, f.pose, survey.K, stride=a.stride, max_range=a.max_depth + 0.5,
                                rgb=f.rgb)
    lidar_used = sum(grid.integrate_lidar(f.lidar, f.pose, survey.K, f.rgb, max_range=a.max_depth + 0.5)
                     for f in survey.frames if f.lidar is not None)
    pts = grid.occupied_points()
    grid.save(os.path.join(out, "voxels.npz"), extra={"poses": poses})
    write_ply(os.path.join(out, "cloud.ply"), pts, grid.occupied_colors())
    report = dict(survey.stats, **stats, **extra, poses=poses, resolution=a.res, grid_shape=[int(s) for s in shape],
                  occupied_voxels=int(len(pts)), observed_fraction=grid.observed_fraction(), pixels_fused=used,
                  lidar_points_fused=lidar_used,
                  seconds=round(time.time() - t0, 1))
    json.dump(report, open(os.path.join(out, "build_report.json"), "w"), indent=2)
    print(json.dumps(report, indent=2))
    print(f"map: {os.path.join(out, 'voxels.npz')}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
