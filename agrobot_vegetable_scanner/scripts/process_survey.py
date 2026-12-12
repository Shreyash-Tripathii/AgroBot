#!/usr/bin/env python3
"""PC: build the voxel map of the newest pushed survey and send it back to the robot.

  ros2 run agrobot_vegetable_scanner process_survey.py [name] [--surveys DIR] [--robot user@host | --local]
                                                       [--no-push] [-- <build_voxel_map.py options>]

1. Picks `<surveys>/<name>_3d` (default: the newest; `map_<YYYYmmdd_HHMMSS>` names sort by their time, others by
   modification time). <surveys> = $AGROBOT_PC_SURVEYS or <workspace>/data/surveys, where survey_push.sh puts them.
2. Runs build_voxel_map.py on it (--poses auto: re-localised against the map when slam_toolbox closed a loop).
3. Copies voxels.npz, cloud.ply, build_report.json (+ relocalized_poses.csv) back to the robot's
   `<robot_maps_dir>/<name>_3d/` (robot and robot_maps_dir from the survey's survey_info.yaml, written by
   survey_push.sh), so `autonomy*.launch.py mode:=localization voxel:=true` and row_scan.launch.py find it.
"""
from __future__ import annotations

import argparse
import glob
import os
import re
import shutil
import subprocess
import sys
from datetime import datetime

import yaml

from agrobot_navigation.paths import data_dir as ws_data

RESULTS = ("voxels.npz", "cloud.ply", "build_report.json", "relocalized_poses.csv")


def survey_time(path: str) -> float:
    m = re.search(r"(\d{8}_\d{6})_3d$", path.rstrip("/"))
    if m:
        return datetime.strptime(m.group(1), "%Y%m%d_%H%M%S").timestamp()
    return os.path.getmtime(path)


def pick_survey(surveys: str, name: str = "") -> str:
    if name:
        d = os.path.join(surveys, name if name.endswith("_3d") else name + "_3d")
        if not os.path.isdir(os.path.join(d, "bag")):
            raise SystemExit(f"no survey '{d}' (with a bag)")
        return d
    found = [d for d in glob.glob(os.path.join(surveys, "*_3d")) if os.path.isdir(os.path.join(d, "bag"))]
    if not found:
        raise SystemExit(f"no survey in {surveys}: map with record:=true and let the robot push it (survey_push.sh)")
    return max(found, key=survey_time)


def push_back(survey: str, robot: str, maps_dir: str) -> list:
    """Copy the build results to <maps_dir>/<name>_3d on the robot (robot 'local' = this machine)."""
    files = [os.path.join(survey, f) for f in RESULTS if os.path.isfile(os.path.join(survey, f))]
    dest = os.path.join(maps_dir, os.path.basename(survey.rstrip("/")))
    if robot == "local":
        os.makedirs(dest, exist_ok=True)
        for f in files:
            if os.path.abspath(os.path.dirname(f)) != os.path.abspath(dest):
                shutil.copy(f, dest)
    else:
        ssh = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10"]
        subprocess.run(ssh + [robot, f"mkdir -p '{dest}'"], check=True)
        subprocess.run(["rsync", "-a", "-e", " ".join(ssh)] + files + [f"{robot}:{dest}/"], check=True)
    return [os.path.basename(f) for f in files]


def main() -> int:
    argv = sys.argv[1:]
    build_args = argv[argv.index("--") + 1:] if "--" in argv else []
    argv = argv[:argv.index("--")] if "--" in argv else argv
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("name", nargs="?", default="")
    ap.add_argument("--surveys", default=os.environ.get("AGROBOT_PC_SURVEYS") or ws_data("surveys"))
    ap.add_argument("--robot", default="", help="user@host to send the result to (default: from survey_info.yaml)")
    ap.add_argument("--local", action="store_true", help="the 'robot' is this machine (simulation)")
    ap.add_argument("--no-push", action="store_true", help="build only")
    a = ap.parse_args(argv)
    surveys = os.path.expanduser(a.surveys)
    if not os.path.isabs(surveys):
        surveys = os.path.join(os.path.expanduser("~"), surveys)
    survey = pick_survey(surveys, a.name)
    print(f"survey: {survey}", flush=True)
    build = os.path.join(os.path.dirname(os.path.abspath(__file__)), "build_voxel_map.py")
    rc = subprocess.call([sys.executable, build, survey] + build_args)
    if rc:
        print(f"build_voxel_map.py failed ({rc}): nothing sent back")
        return rc
    if a.no_push:
        return 0
    info_path = os.path.join(survey, "survey_info.yaml")
    info = (yaml.safe_load(open(info_path)) or {}) if os.path.isfile(info_path) else {}
    robot = "local" if a.local else (a.robot or str(info.get("robot", "")))
    maps_dir = str(info.get("robot_maps_dir", ""))
    if not robot or not maps_dir:
        print(f"no robot / robot_maps_dir in {info_path}: pass --robot (and push by hand); results stay in {survey}")
        return 1
    sent = push_back(survey, robot, maps_dir)
    print(f"sent {', '.join(sent)} -> {robot}:{maps_dir}/{os.path.basename(survey)}/")
    print("on the robot: localization with voxel:=true shows it; row_scan.launch.py uses it")
    return 0


if __name__ == "__main__":
    sys.exit(main())
