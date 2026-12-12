"""Where the software keeps the data it creates: everything lives under `<workspace>/data/`, never in $HOME.

  data/crop_registry/   fruit databases + snapshots of every scan (row_<time>/, sim/)
  data/surveys/         mapping surveys pushed by the robot to the PC (process_survey.py reads here)
  data/sim_surveys/     survey bags recorded by sim_validation.launch.py record:=true
  data/scan_map/        the voxel map copied to the hardware RPi for a split row scan
  data/models/          detector weights (capsicum_416.onnx, yoloe-*/ ...; not in git)
  data/dds/             the CycloneDDS files of this machine (cyclonedds.xml on the RPis, cyclonedds_pc.xml on the PC)
  data/hil/             hardware-in-the-loop helper files
  data/emra_paper/, legacy/, backups/   old experiment results, old clones / repos, SD-card images (not used by the code)
  data/emra_results/    results of the EMRA trial scripts
  data/vegetable_live_report.json

The workspace is $AGROBOT_WS (set in /etc/default/agrobot on the RPis) or, if that is not set, the workspace this package
is installed in. Maps stay in the package's own `maps/` folder (see maps.py).
"""
import os

from ament_index_python.packages import get_package_share_directory


def workspace_root() -> str:
    ws = os.environ.get('AGROBOT_WS', '')
    if ws and os.path.isdir(ws):
        return os.path.abspath(ws)
    share = get_package_share_directory('agrobot_navigation')          # <ws>/install/<pkg>/share/<pkg>
    return os.path.abspath(os.path.join(share, '..', '..', '..', '..'))


def data_dir(*parts: str) -> str:
    """<workspace>/data/<parts> (the folder `data` itself is created; the parts are not).

    `data/COLCON_IGNORE` keeps colcon from treating an old clone or a backup kept in there (data/legacy) as a second copy of
    every package when it is run from the workspace root.
    """
    root = os.path.join(workspace_root(), 'data')
    try:
        os.makedirs(root, exist_ok=True)
        open(os.path.join(root, 'COLCON_IGNORE'), 'a').close()
    except OSError:
        pass
    return os.path.join(root, *parts)
