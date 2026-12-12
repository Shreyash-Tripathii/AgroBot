"""Where the maps live: the `maps/` folder of agrobot_navigation in the workspace SOURCE tree (so maps saved by a
mapping run survive a rebuild and stay beside the 3D surveys `<map name>_3d/`), or `share/.../maps` when there is no
source tree. Used by the autonomy launch file and by the survey tools of agrobot_vegetable_scanner."""
import glob
import os

from ament_index_python.packages import get_package_share_directory

from agrobot_navigation.paths import workspace_root


def source_maps_dir(pkg_name: str = 'agrobot_navigation') -> str:
    """maps/ of the package in the workspace source tree (backup copies ignored); not created."""
    share_dir = get_package_share_directory(pkg_name)
    ws_root = workspace_root()      # $AGROBOT_WS, else the install prefix's workspace
    src_candidates = [p for p in glob.glob(os.path.join(ws_root, 'src', '**', pkg_name), recursive=True)
                      if 'backup' not in p.lower()]
    if src_candidates:
        return os.path.join(min(src_candidates, key=len), 'maps')
    return os.path.join(share_dir, 'maps')


def resolve_maps_directory(pkg_name: str = 'agrobot_navigation') -> str:
    maps_dir = source_maps_dir(pkg_name)
    os.makedirs(maps_dir, exist_ok=True)
    return maps_dir


def maps_dirs() -> list:
    """[maps/, maps/sim/]: the real robot's maps and the simulation's."""
    base = source_maps_dir()
    return [base, os.path.join(base, 'sim')]


def resolve_latest_map_yaml(maps_dir: str, requested_name: str) -> str:
    if requested_name:
        base = requested_name[:-5] if requested_name.endswith('.yaml') else requested_name
        candidate = base if os.path.isabs(base) else os.path.join(maps_dir, base)
        return candidate + '.yaml'

    pointer_file = os.path.join(maps_dir, 'latest_map.txt')
    if os.path.isfile(pointer_file):
        with open(pointer_file, 'r', encoding='utf-8') as f:
            last_name = f.read().strip()
        if last_name:
            candidate = os.path.join(maps_dir, last_name + '.yaml')
            if os.path.isfile(candidate):
                return candidate

    yaml_files = glob.glob(os.path.join(maps_dir, '*.yaml'))
    if not yaml_files:
        raise RuntimeError(
            f"No maps found in '{maps_dir}' and no map_name was provided! "
            f"Run with mode:=mapping or explore:=true first."
        )
    return max(yaml_files, key=os.path.getmtime)
