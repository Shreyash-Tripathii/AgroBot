#!/usr/bin/env python3
"""
AgroBot telemetry for Foxglove Studio: bridge + monitor (+ open Studio).

  ros2 launch agrobot_bringup foxglove.launch.py sim:=true studio:=true     # with the Gazebo sim
  ros2 launch agrobot_bringup foxglove.launch.py studio:=true               # real robot (run on a PC
                                                                              #  or on the RPi)
In Foxglove Studio: Layouts -> Import from file... and pick
  <agrobot_bringup>/foxglove/layouts/agrobot_mission_control.json   (dashboard)
  <agrobot_bringup>/foxglove/layouts/agrobot_engineering.json       (plots / tuning)
or open Studio on ws://<host>:8765 from another PC when address/port are reachable.

Starts
  foxglove_bridge   ROS 2 <-> Foxglove websocket (topics, TF, parameters, services, /cmd_vel publish)
  arm_commander     /arm_commander/{plan,execute,stop,status}: MoveIt as services (Arm Planner panel)
  autonomy_manager  /autonomy_manager/*: start / stop autonomy.launch.py (explore, mapping, localization)
  telemetry_monitor /diagnostics: System (this computer) and controller_manager states; plots use the source topics
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim = ParameterValue(LaunchConfiguration('sim'), value_type=bool)
    port = ParameterValue(LaunchConfiguration('port'), value_type=int)

    bridge = Node(
        package='foxglove_bridge', executable='foxglove_bridge', name='foxglove_bridge',
        output='log',
        respawn=True, respawn_delay=3.0,    # a bridge that died at boot (DDS not ready) must come back by itself
        parameters=[{
            'port': port,
            'address': LaunchConfiguration('address'),
            'use_sim_time': sim,
            'send_buffer_limit': 200000000,   # large latched maps / images
            'max_qos_depth': 500,             # keep the lidar log history (/lidar_manager/log)
            # No 'parameters' / 'parametersSubscribe': the bridge then never polls every node's parameters. Polling made the EKF
            # ('imu1') and move_group (joint_limits.*.has_jerk_limits) log "Failed to get parameters" every few seconds
            # (the Foxglove Parameters panel is off; use `ros2 param get/set` instead).
            'capabilities': ['clientPublish', 'services', 'connectionGraph', 'assets'],
        }],
    )

    monitor = Node(
        package='agrobot_bringup', executable='telemetry_monitor.py', name='telemetry_monitor',
        output='log',
        parameters=[{
            'use_sim_time': sim,
            'temp_warn_c': ParameterValue(LaunchConfiguration('temp_warn_c'), value_type=float),
            'temp_error_c': ParameterValue(LaunchConfiguration('temp_error_c'), value_type=float),
            'controllers': True,        # controller_manager / hardware states (reachable over DDS from the other RPi)
        }],
        condition=IfCondition(LaunchConfiguration('monitor')),
    )

    commander = Node(
        package='agrobot_bringup', executable='arm_commander.py', name='arm_commander',
        output='log', parameters=[{'use_sim_time': sim}],
        condition=IfCondition(LaunchConfiguration('arm_commander')),
    )

    autonomy = Node(
        package='agrobot_bringup', executable='autonomy_manager.py', name='autonomy_manager',
        output='screen', parameters=[{
            'use_sim_time': sim, 'sim': sim,
            # default = autonomy.launch.py (DWB + AMCL), emra = autonomy_emra.launch.py (EMRA controller + localizer)
            # change live: ros2 param set /autonomy_manager stack emra
            'stack': LaunchConfiguration('stack'),
            # appended to every autonomy launch, e.g. "record:=true voxel:=true": mapping records the 3D survey
            # (pushed to the PC when it stops), localization loads that map's voxel layer
            'extra_args': LaunchConfiguration('autonomy_args')}],
        condition=IfCondition(LaunchConfiguration('autonomy_manager')),
    )

    studio = ExecuteProcess(
        cmd=['foxglove-studio',
             ['foxglove://open?ds=foxglove-websocket&ds.url=ws://localhost:', LaunchConfiguration('port')]],
        output='log', condition=IfCondition(LaunchConfiguration('studio')),
        additional_env={'DISPLAY': os.environ.get('DISPLAY', ':0')},
    )

    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false', description='true with the Gazebo sim'),
        DeclareLaunchArgument('port', default_value='8765'),
        DeclareLaunchArgument('address', default_value='0.0.0.0',
                              description='Listen address (0.0.0.0 = reachable from other machines)'),
        DeclareLaunchArgument('monitor', default_value='true',
                              description='Run telemetry_monitor (/diagnostics: system + controller states)'),
        DeclareLaunchArgument('temp_warn_c', default_value='80.0',
                              description='CPU temperature that turns Health yellow'),
        DeclareLaunchArgument('temp_error_c', default_value='90.0',
                              description='CPU temperature that turns Health red'),
        DeclareLaunchArgument('arm_commander', default_value='true',
                              description='Run arm_commander (plan/execute services for the Arm Planner panel)'),
        DeclareLaunchArgument('autonomy_manager', default_value='true',
                              description='Run autonomy_manager (start / stop autonomy.launch.py from Foxglove)'),
        DeclareLaunchArgument('autonomy_args', default_value='',
                              description='extra args for every autonomy launch, e.g. "record:=true voxel:=true"'),
        DeclareLaunchArgument('stack', default_value='default',
                              description='default (DWB + AMCL) | emra (EMRA controller + EMRA localizer) for the autonomy buttons'),
        DeclareLaunchArgument('studio', default_value='false',
                              description='Open Foxglove Studio connected to the bridge'),
        bridge, monitor, commander, autonomy, studio,
    ])
