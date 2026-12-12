"""Serve a voxel map: ros2 launch agrobot_vegetable_scanner voxel_map_server.launch.py map:=<dir or voxels.npz> [sim:=true]"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("map", description="voxel map directory (with voxels.npz) or the .npz file"),
        DeclareLaunchArgument("sim", default_value="false"),
        DeclareLaunchArgument("moveit", default_value="true", description="also feed MoveIt's planning scene"),
        DeclareLaunchArgument("frame", default_value="map", description="frame the map is expressed in"),
        Node(package="agrobot_vegetable_scanner", executable="voxel_map_server.py", name="voxel_map_server",
             output="screen", parameters=[{"map": LaunchConfiguration("map"), "moveit": LaunchConfiguration("moveit"),
                                           "use_sim_time": LaunchConfiguration("sim"),
                                           "frame": LaunchConfiguration("frame")}]),
    ])
