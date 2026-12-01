"""Headless planner_server with ALL planners of configs/nav2_params.yaml on a static map (G1/G3/G4/G5).
  ros2 launch ~/emra_results/configs/g1_planners.launch.py map:=~/emra_results/env_A/map_sim.yaml"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PARAMS = os.path.expanduser('~/emra_results/configs/nav2_params.yaml')

def generate_launch_description():
    over = {'use_sim_time': False}
    gcm = {'global_costmap': {'ros__parameters': {'use_sim_time': False, 'plugins': ['static_layer', 'inflation_layer']}}}
    return LaunchDescription([
        DeclareLaunchArgument('map'),
        Node(package='tf2_ros', executable='static_transform_publisher', arguments=['--frame-id', 'map', '--child-frame-id', 'base_footprint']),
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='log',
             parameters=[{'yaml_filename': LaunchConfiguration('map'), 'use_sim_time': False}]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server', output='log',
             parameters=[PARAMS, over, gcm]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_g1', output='log',
             parameters=[{'autostart': True, 'node_names': ['map_server', 'planner_server'], 'use_sim_time': False}]),
    ])
