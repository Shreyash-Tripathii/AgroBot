"""Where a map's 3D survey lives: `<maps dir>/<map name>_3d/` beside `<map name>.yaml`.

  <map name>_3d/bag/            recorded by `autonomy*.launch.py mode:=mapping record:=true`
  <map name>_3d/params/         copies of the config files in use (slam, nav2, ...)
  <map name>_3d/survey_info.yaml
  <map name>_3d/voxels.npz ...  written by `build_voxel_map.py`
"""
import glob
import os
import sys

from agrobot_navigation.maps import maps_dirs  # noqa: F401  (re-exported: the tests patch survey.maps_dirs)

RED = "\033[1;97;41m"
OFF = "\033[0m"


def survey_dir(map_yaml: str) -> str:
    return os.path.splitext(map_yaml)[0] + "_3d"


def latest_survey(need: str = "bag") -> str:
    """Newest `*_3d` directory (by modification time) that contains `need` (bag/ or voxels.npz); '' if none."""
    found = [d for m in maps_dirs() for d in glob.glob(os.path.join(m, "*_3d")) if os.path.exists(os.path.join(d, need))]
    return max(found, key=os.path.getmtime) if found else ""


def current_voxel_map(sim: bool = False) -> tuple:
    """(voxels.npz of the map named in latest_map.txt, that map's name): what localization loads by default.
    The path is '' when that map has no voxel map yet."""
    maps = maps_dirs()[1 if sim else 0]
    pointer = os.path.join(maps, "latest_map.txt")
    name = open(pointer).read().strip() if os.path.isfile(pointer) else ""
    npz = os.path.join(maps, name + "_3d", "voxels.npz") if name else ""
    return (npz if npz and os.path.isfile(npz) else ""), name


def red_banner(lines: list) -> None:
    w = max(len(s) for s in lines) + 6
    print("\n" + "".join(f"{RED}{s.center(w)}{OFF}\n" for s in [""] + lines + [""]), file=sys.stderr, flush=True)
