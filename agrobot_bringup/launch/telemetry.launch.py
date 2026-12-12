#!/usr/bin/env python3
"""
Telemetry / operator-side launch for the SECOND RPi (the one that is not wired to the ESP32).

  ros2 launch agrobot_bringup telemetry.launch.py
  ros2 launch agrobot_bringup telemetry.launch.py autonomy:=true                 # explore (default)
  ros2 launch agrobot_bringup telemetry.launch.py autonomy:=true mode:=localization map_name:=field1
  stack:=default|emra   -> default: DWB + AMCL (autonomy.launch.py); emra: EMRA controller + EMRA localizer
                           (autonomy_emra.launch.py). Used by autonomy:=true and by the Foxglove autonomy buttons.
  mode:=explore | mapping | localization  (explore = autonomy mapping + explore:=true)

DDS discovery is limited to the RPis, so the laptop never joins the ROS graph: it only opens a
Foxglove Studio websocket to  ws://<this-rpi>:8765 . Everything the Arm Planner panel needs is
therefore started here:

  lidar_manager                 runs laser.launch.py (sllidar_node + arm filter): /lidar_manager/{start,stop,restart,status,log}, so the
                                lidar launch can be stopped / relaunched and its logs read from Foxglove;
                                /scan_raw -> /scan
  foxglove_bridge               websocket 8765, topics / TF / services / client publishing
  arm_commander                 /arm_commander/{plan,execute,stop,status}, wraps MoveIt's
                                /plan_kinematic_path and /execute_trajectory as plain services
  telemetry_monitor             /diagnostics and /telemetry/* (CPU/temperature shown are of THIS RPi)

Stays on the hardware RPi (hardware.launch.py, moveit:=true): move_group (/compute_ik,
/plan_kinematic_path, /execute_trajectory, /robot_description_semantic), robot_state_publisher
(/robot_description) and the controllers. This launch reaches them over DDS.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration


def _include(pkg, name, args=None, condition=None):
    path = os.path.join(get_package_share_directory(pkg), 'launch', name)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments=(args or {}).items(), condition=condition)


def _autonomy(context):
    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    if mode not in ('explore', 'mapping', 'localization'):
        raise RuntimeError(f"mode:='{mode}' invalid; use explore, mapping or localization")
    if LaunchConfiguration('autonomy').perform(context).strip().lower() not in ('true', '1', 'yes'):
        return []
    emra = LaunchConfiguration('stack').perform(context).strip().lower() == 'emra'
    launch_file = 'autonomy_emra.launch.py' if emra else 'autonomy.launch.py'
    args = {
        'mode': 'mapping' if mode == 'explore' else mode,
        'explore': 'true' if mode == 'explore' else 'false',
        'map_name': LaunchConfiguration('map_name'),
        'controller': 'emra' if emra else 'dwb',
    }
    for tok in LaunchConfiguration('autonomy_args').perform(context).split():   # 'key:=value ...', like the Foxglove buttons
        key, sep, val = tok.partition(':=')
        if sep:
            args[key] = val
    return [_include('agrobot_navigation', launch_file, args)]


def generate_launch_description():
    lc = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('lidar', default_value='true', description='Launch the RPLidar (+ arm filter)'),
        DeclareLaunchArgument('port', default_value='8765', description='Foxglove websocket port'),
        DeclareLaunchArgument('address', default_value='0.0.0.0',
                              description='Foxglove bridge listen address (reachable from the laptop)'),
        DeclareLaunchArgument('arm_commander', default_value='false',
                              description='Run the Arm Planner plan/execute services HERE (default: they run on the hardware RPi)'),
        DeclareLaunchArgument('monitor', default_value='true', description='Run telemetry_monitor'),
        DeclareLaunchArgument('stack', default_value='default',
                              description='default (DWB + AMCL) | emra (EMRA controller + EMRA localizer), also for the Foxglove buttons'),
        DeclareLaunchArgument('autonomy_args', default_value='record:=true voxel:=true',
                              description='Appended to every autonomy launch of the Foxglove buttons: mapping records '
                                          'the 3D survey (and pushes it to the PC), localization loads its voxel map'),
        DeclareLaunchArgument('autonomy', default_value='false',
                              description='Also launch agrobot_navigation autonomy.launch.py'),
        DeclareLaunchArgument('mode', default_value='explore',
                              description='With autonomy:=true: explore | mapping | localization'),
        DeclareLaunchArgument('map_name', default_value='',
                              description='Map name for mapping (save) / localization (load); empty = auto'),

        Node(package='agrobot_bringup', executable='lidar_manager.py', name='lidar_manager', output='screen',
             parameters=[{'autostart': True}],
             condition=IfCondition(lc('lidar'))),
        _include('agrobot_bringup', 'foxglove.launch.py', {
            'port': lc('port'), 'address': lc('address'),
            'arm_commander': lc('arm_commander'), 'monitor': lc('monitor'), 'stack': lc('stack'),
            'autonomy_args': lc('autonomy_args')}),
        OpaqueFunction(function=_autonomy),
    ])
