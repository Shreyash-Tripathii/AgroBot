"""Full Nav2 (AMCL on env_X/map_sim) with ALL planners of configs/nav2_params.yaml, for G6.
  ros2 launch ~/emra_results/configs/nav2_sim.launch.py env:=A"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PARAMS = os.path.expanduser('~/emra_results/configs/nav2_params.yaml')

def setup(context):
    env = LaunchConfiguration('env').perform(context)
    mp = os.path.expanduser(f'~/emra_results/env_{env}/map_sim.yaml')
    sim = {'use_sim_time': True}
    def nav2(pkg, exe, name, extra=None, remap=None):
        return Node(package=pkg, executable=exe, name=name, output='log', parameters=[PARAMS, sim] + (extra or []), remappings=remap or [])
    return [
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='log', parameters=[PARAMS, sim, {'yaml_filename': mp}]),
        nav2('nav2_amcl', 'amcl', 'amcl'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_localization', output='log',
             parameters=[sim, {'autostart': True, 'node_names': ['map_server', 'amcl']}]),
        nav2('nav2_controller', 'controller_server', 'controller_server', remap=[('/cmd_vel', '/cmd_vel_nav')]),
        nav2('nav2_smoother', 'smoother_server', 'smoother_server'),
        nav2('nav2_planner', 'planner_server', 'planner_server'),
        nav2('nav2_behaviors', 'behavior_server', 'behavior_server'),
        nav2('nav2_bt_navigator', 'bt_navigator', 'bt_navigator'),
        nav2('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother', remap=[('/cmd_vel', '/cmd_vel_nav'), ('/cmd_vel_smoothed', '/cmd_vel')]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation', output='log',
             parameters=[sim, {'autostart': True, 'node_names': ['controller_server', 'smoother_server', 'planner_server', 'behavior_server', 'bt_navigator', 'velocity_smoother']}]),
        # ground truth: first transform of the world pose stream is the robot model (the bridge strips names)
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='log',
             arguments=[f'/world/env_{env}/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'],
             remappings=[(f'/world/env_{env}/dynamic_pose/info', '/gt/pose_info')], parameters=[sim]),
    ]

def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('env', default_value='A'), OpaqueFunction(function=setup)])
