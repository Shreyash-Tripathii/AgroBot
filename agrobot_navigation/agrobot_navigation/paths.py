"""Where the software keeps the data it creates: everything lives under `<workspace>/data/`, never in $HOME.

  data/crop_registry/   fruit databases + snapshots of every scan (row_<time>/, sim/)
  data/surveys/         mapping surveys pushed by the robot to the PC (process_survey.py reads here)
  data/sim_surveys/     survey bags recorded by sim_validation.launch.py record:=true
  data/scan_map/        the voxel map copied to the hardware RPi for a split row scan
  data/models/          detector weights (capsicum_416.onnx, yoloe-*/ ...; not in git)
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
    """<workspace>/data/<parts>; not created."""
    return os.path.join(workspace_root(), 'data', *parts)
