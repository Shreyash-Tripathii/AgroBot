"""Persistent Nav2 for the real-robot trials (map_server + AMCL + Nav2 with NavFn and AS-EMRA). Start ONCE: real_nav_ctl.sh start A"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
PARAMS = os.path.expanduser('~/emra_results/configs/nav2_params_real.yaml')
def setup(context):
    env = LaunchConfiguration('env').perform(context); mp = os.path.expanduser(f'~/emra_results/env_{env}/map_real.yaml'); st = {'use_sim_time': False}
    def n(pkg, exe, name, remap=None): return Node(package=pkg, executable=exe, name=name, output='log', parameters=[PARAMS, st], remappings=remap or [])
    loc = Node(package='agrobot_navigation', executable='global_localizer.py', name='global_localizer', output='screen', parameters=[st])
    return [TimerAction(period=3.0, actions=[loc]), Node(package='nav2_map_server', executable='map_server', name='map_server', output='log', parameters=[PARAMS, st, {'yaml_filename': mp}]),
            n('nav2_amcl', 'amcl', 'amcl'),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_localization', output='log', parameters=[st, {'autostart': True, 'node_names': ['map_server', 'amcl']}]),
            n('nav2_controller', 'controller_server', 'controller_server', [('/cmd_vel', '/cmd_vel_nav')]), n('nav2_smoother', 'smoother_server', 'smoother_server'),
            n('nav2_planner', 'planner_server', 'planner_server'), n('nav2_behaviors', 'behavior_server', 'behavior_server'), n('nav2_bt_navigator', 'bt_navigator', 'bt_navigator'),
            n('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother', [('/cmd_vel', '/cmd_vel_nav'), ('/cmd_vel_smoothed', '/cmd_vel')]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation', output='log',
                 parameters=[st, {'autostart': True, 'node_names': ['controller_server', 'smoother_server', 'planner_server', 'behavior_server', 'bt_navigator', 'velocity_smoother']}])]
def generate_launch_description(): return LaunchDescription([DeclareLaunchArgument('env', default_value='A'), OpaqueFunction(function=setup)])
