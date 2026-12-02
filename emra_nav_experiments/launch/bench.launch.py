"""The Nav2 stack of one experiment run, from ONE generated parameter file (lib/configs.py).

  ros2 launch <this file> params:=run/nav2.yaml map:=map.yaml loc:=amcl|emra|none nav:=true|false [bt:=tree.xml]
                          [static_pose:=x,y,yaw]   (planner/smoother benchmark: no localizer, a static map->base TF)
Same node set, names and remappings as agrobot_navigation/autonomy.launch.py.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context, *a, **k):
    g = lambda n: LaunchConfiguration(n).perform(context)
    params, loc, nav, bt, static = g('params'), g('loc'), g('nav') == 'true', g('bt'), g('static_pose')
    sim = {'use_sim_time': g('use_sim_time') == 'true'}
    nodes = []

    def node(pkg, exe, name=None, extra=(), remap=()):
        kw = dict(package=pkg, executable=exe, output='screen', parameters=[params, sim, *extra], remappings=list(remap))
        if name:
            kw['name'] = name
        nodes.append(Node(**kw))

    def manager(name, managed):
        nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name=name, output='screen',
                          parameters=[sim, {'autostart': True, 'node_names': managed, 'bond_timeout': 10.0}]))

    loc_nodes = []
    if g('map'):
        node('nav2_map_server', 'map_server', 'map_server', extra=[{'yaml_filename': g('map')}])
        loc_nodes.append('map_server')
    if loc == 'amcl':
        node('nav2_amcl', 'amcl', 'amcl')
        loc_nodes.append('amcl')
    elif loc == 'emra':
        node('agrobot_emra_localization', 'emra_localizer', 'emra_localizer')
        loc_nodes.append('emra_localizer')
    if loc_nodes:
        manager('lifecycle_manager_localization', loc_nodes)
    if static:
        x, y, yaw = static.split(',')
        nodes.append(Node(package='tf2_ros', executable='static_transform_publisher',
                          arguments=['--x', x, '--y', y, '--yaw', yaw, '--frame-id', 'map', '--child-frame-id', 'base_footprint']))
        node('nav2_planner', 'planner_server', 'planner_server')
        node('nav2_smoother', 'smoother_server', 'smoother_server')
        manager('lifecycle_manager_navigation', ['planner_server', 'smoother_server'])
    elif nav:
        node('nav2_controller', 'controller_server', remap=[('/cmd_vel', '/cmd_vel_nav')])
        node('nav2_smoother', 'smoother_server', 'smoother_server')
        node('nav2_planner', 'planner_server', 'planner_server')
        node('nav2_behaviors', 'behavior_server', 'behavior_server')
        node('nav2_bt_navigator', 'bt_navigator', 'bt_navigator', extra=[{'default_nav_to_pose_bt_xml': bt}] if bt else [])
        node('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother',
             remap=[('/cmd_vel', '/cmd_vel_nav'), ('/cmd_vel_smoothed', '/cmd_vel')])
        manager('lifecycle_manager_navigation',
                ['controller_server', 'smoother_server', 'planner_server', 'behavior_server', 'bt_navigator', 'velocity_smoother'])
    return nodes


def generate_launch_description():
    args = [DeclareLaunchArgument(n, default_value=v) for n, v in
            (('params', ''), ('map', ''), ('loc', 'amcl'), ('nav', 'false'), ('bt', ''), ('static_pose', ''), ('use_sim_time', 'true'))]
    return LaunchDescription(args + [OpaqueFunction(function=setup)])
