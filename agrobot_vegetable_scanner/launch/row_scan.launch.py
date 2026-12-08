"""One-command row scan (run it on the telemetry RPi, next to Nav2):

  ros2 launch agrobot_vegetable_scanner row_scan.launch.py row_length:=5.0 [scan_side:=left] [data_dir:=...]

Needs, already running: Nav2 in LOCALIZATION mode (Foxglove 'Localization' button; the mission checks it and refuses
to move otherwise), the hardware stack with move_group / arm_controller, and the vegetable detector on the hardware
RPi (it owns the USB camera):  ros2 launch agrobot_vegetable_scanner detector.launch.py

Starts moveit_servo + canopy_scanner (disabled until the checks pass) + crop_registry (database in data_dir, default
~/agrobot_crop_registry/row_<time>/crop_registry.db) and row_scan_mission.py, which drives row_length metres straight
ahead of where the robot stands, turns round and drives back while the scanner sweeps / centres / peeks, prints how
many vegetables it registered and exits; everything this launch started stops with it.
Arguments: row_length (m, required), scan_side, data_dir, speed (m/s, 0 = Nav2's own limit; the scanner caps it to
what the detector can cover anyway), servo (false if moveit_servo runs elsewhere), row_planes, sim.
"""
import os
import time

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

PKG = get_package_share_directory("agrobot_vegetable_scanner")


def launch_setup(context, *args, **kwargs):
    arg = lambda n: LaunchConfiguration(n).perform(context).strip()
    try:
        row_length = float(arg("row_length"))
    except ValueError:
        row_length = 0.0
    if row_length <= 0:
        raise RuntimeError("row_length:=<metres> is required, e.g. row_length:=5.0")
    sim = arg("sim").lower() in ("1", "true", "yes")
    data_dir = os.path.expanduser(arg("data_dir") or
                                  os.path.join("~/agrobot_crop_registry", "row_" + time.strftime("%Y%m%d_%H%M%S")))
    os.makedirs(data_dir, exist_ok=True)
    stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(PKG, "launch", "scanner.launch.py")),
        launch_arguments={"sim": str(sim).lower(), "detector": "false", "servo": arg("servo"), "scanner": "true",
                          "registry": "true", "scanner_enabled": "false", "scan_side": arg("scan_side"),
                          "row_planes": arg("row_planes"), "data_dir": data_dir}.items())
    mission = Node(package="agrobot_vegetable_scanner", executable="row_scan_mission.py", name="row_scan_mission",
                   output="screen", emulate_tty=True,
                   parameters=[{"use_sim_time": sim, "row_length": row_length, "speed": float(arg("speed")),
                                "db": os.path.join(data_dir, "crop_registry.db"), "validate": False}])
    return [stack, mission,
            RegisterEventHandler(OnProcessExit(target_action=mission, on_exit=[
                EmitEvent(event=Shutdown(reason="row scan finished"))]))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("row_length", default_value="", description="metres to drive along the row (required)"),
        DeclareLaunchArgument("scan_side", default_value="left"),
        DeclareLaunchArgument("data_dir", default_value="", description="registry folder (default: a new one per run)"),
        DeclareLaunchArgument("speed", default_value="0.0"),
        DeclareLaunchArgument("servo", default_value="true"),
        DeclareLaunchArgument("row_planes", default_value=""),
        DeclareLaunchArgument("sim", default_value="false"),
        OpaqueFunction(function=launch_setup),
    ])
