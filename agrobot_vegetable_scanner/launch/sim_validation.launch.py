"""One-command simulation validation of the crop scanner.

  ros2 launch agrobot_vegetable_scanner sim_validation.launch.py [gui:=false] [foxglove:=true] [mission:=true]

Starts: Gazebo with agrobot_gazebo worlds/agricultural_row.sdf (agrobot_gazebo sim.launch.py: robot, arm, camera, ros2_control,
EKF, move_group), Nav2 in localization mode on agrobot_gazebo worlds/agricultural_row_map (AMCL, known start pose), moveit_servo,
the detector (OpenCV colour backend on the Gazebo camera), canopy_scanner, crop_registry, foxglove_bridge, and
(mission:=true) row_scan_mission.py, which drives up the lane and back and then prints the validate_run.py report.
The registry starts empty on every run: data_dir (default <workspace>/data/crop_registry/sim) is cleared first.
"""
import os
import shutil
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

GAZ = get_package_share_directory("agrobot_gazebo")      # worlds + textures


def include(pkg, launch_file, **args):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(pkg), "launch", launch_file)),
        launch_arguments={k: str(v) if not hasattr(v, "perform") else v for k, v in args.items()}.items())


from agrobot_navigation.paths import data_dir as ws_data  # noqa: E402


def clear_registry(context, *args, **kwargs):
    d = os.path.expanduser(LaunchConfiguration("data_dir").perform(context))
    if os.path.isdir(d):
        shutil.rmtree(d)
    os.makedirs(d, exist_ok=True)
    return []


def generate_launch_description():
    data_dir = LaunchConfiguration("data_dir")
    is_emra = IfCondition(PythonExpression(["'", LaunchConfiguration("stack"), "' == 'emra'"]))
    not_emra = IfCondition(PythonExpression(["'", LaunchConfiguration("stack"), "' != 'emra'"]))
    bag = ws_data("sim_surveys", "survey_" + time.strftime("%Y%m%d_%H%M%S"))
    mission = Node(package="agrobot_vegetable_scanner", executable="row_scan_mission.py", name="row_scan_mission",
                   output="screen", parameters=[{"use_sim_time": True, "speed": LaunchConfiguration("speed"),
                                                 "localizer": PythonExpression(
                                                     ["'emra_localizer' if '", LaunchConfiguration("stack"),
                                                      "' == 'emra' else 'amcl'"]),
                                                 "db": [data_dir, "/crop_registry.db"],
                                                 "report": [data_dir, "/validation_report.json"]}])
    # textures (model://agro_textures) and the robot meshes (model://agrobot_description/meshes/...)
    gz_path = os.pathsep.join(p for p in (os.path.join(GAZ, "models"),
                                          os.path.dirname(get_package_share_directory("agrobot_description")),
                                          os.environ.get("GZ_SIM_RESOURCE_PATH", "")) if p)
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", description="false = headless Gazebo"),
        DeclareLaunchArgument("foxglove", default_value="true", description="start foxglove_bridge (port 8765)"),
        DeclareLaunchArgument("mission", default_value="true",
                              description="drive the lane automatically and print the validation report"),
        DeclareLaunchArgument("speed", default_value="0.12", description="m/s while scanning"),
        DeclareLaunchArgument("data_dir", default_value=ws_data("crop_registry", "sim")),
        DeclareLaunchArgument("stack", default_value="default",
                              description="localisation / navigation stack: default (AMCL + DWB) | emra (EMRA localizer)"),
        DeclareLaunchArgument("voxel_map", default_value="",
                              description="voxel map directory (agrobot_vegetable_scanner): costmap obstacles + MoveIt boxes"),
        DeclareLaunchArgument("record", default_value="false",
                              description="record a survey bag for agrobot_vegetable_scanner (<workspace>/data/sim_surveys/)"),
        OpaqueFunction(function=clear_registry),
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", gz_path),
        include("agrobot_gazebo", "sim.launch.py", world=os.path.join(GAZ, "worlds", "agricultural_row.sdf"),
                gui=LaunchConfiguration("gui"), x=0.0, y=0.0, yaw=0.0),
        TimerAction(period=22.0, condition=not_emra, actions=[
            include("agrobot_navigation", "autonomy.launch.py", sim="true", mode="localization",
                    map_name=os.path.join(GAZ, "worlds", "agricultural_row_map"), global_localize="false",
                    initial_pose="0.0,0.0,0.0", voxel_map=LaunchConfiguration("voxel_map"))]),
        TimerAction(period=22.0, condition=is_emra, actions=[
            include("agrobot_navigation", "autonomy_emra.launch.py", sim="true", mode="localization",
                    map_name=os.path.join(GAZ, "worlds", "agricultural_row_map"), initial_pose="0.0,0.0,0.0",
                    voxel_map=LaunchConfiguration("voxel_map"))]),
        # survey bag (compressed camera: the raw stream would be ~14 MB/s); TF carries the EMRA + arm poses
        TimerAction(period=30.0, condition=IfCondition(LaunchConfiguration("record")), actions=[
            ExecuteProcess(cmd=["ros2", "bag", "record", "-o", bag, "--use-sim-time", "/camera/image_raw/compressed",
                                "/camera/camera_info", "/tf", "/tf_static", "/joint_states", "/ground_truth/poses",
                                "/odometry/filtered", "/amcl_pose", "/scanner/state"], output="log")]),
        TimerAction(period=24.0, actions=[
            include("agrobot_vegetable_scanner", "scanner.launch.py", sim="true", data_dir=data_dir,
                    scan_side="left", voxel_map=LaunchConfiguration("voxel_map"))]),
        TimerAction(period=8.0, condition=IfCondition(LaunchConfiguration("foxglove")), actions=[
            Node(package="foxglove_bridge", executable="foxglove_bridge", name="foxglove_bridge", output="log",
                 parameters=[{"port": 8765, "address": "0.0.0.0", "use_sim_time": True}])]),
        TimerAction(period=38.0, condition=IfCondition(LaunchConfiguration("mission")), actions=[mission]),
        # the run is over once the mission has printed its report
        RegisterEventHandler(OnProcessExit(target_action=mission, on_exit=[EmitEvent(event=Shutdown(
            reason="row_scan_mission finished"))]), condition=IfCondition(LaunchConfiguration("mission"))),
    ])
