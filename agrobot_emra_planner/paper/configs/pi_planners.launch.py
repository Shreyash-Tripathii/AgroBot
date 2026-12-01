"""Headless planner_server (NavFn + AS-EMRA, real-robot params) on env_X/map_real for the onboard latency benchmark. The robot does not move.
  ros2 launch ~/emra_results/configs/pi_planners.launch.py map:=$HOME/emra_results/env_A/map_real.yaml"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
PARAMS = os.path.expanduser('~/emra_results/configs/nav2_params_real.yaml')
def generate_launch_description():
    over = {'use_sim_time': False}; gcm = {'global_costmap': {'ros__parameters': {'use_sim_time': False, 'plugins': ['static_layer', 'inflation_layer']}}}
    return LaunchDescription([DeclareLaunchArgument('map'),
        Node(package='tf2_ros', executable='static_transform_publisher', arguments=['--frame-id', 'map', '--child-frame-id', 'base_footprint']),
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='log', parameters=[{'yaml_filename': LaunchConfiguration('map'), 'use_sim_time': False}]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server', output='log', parameters=[PARAMS, over, gcm]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_bench', output='log', parameters=[{'autostart': True, 'node_names': ['map_server', 'planner_server'], 'use_sim_time': False}])])
