#!/usr/bin/env python3
"""
AgroBot telemetry: ONE RViz window for everything, for the simulation and the real robot.

  ros2 launch agrobot_telemetry telemetry.launch.py sim:=true   # next to agrobot_gazebo sim.launch.py
  ros2 launch agrobot_telemetry telemetry.launch.py             # next to hardware.launch.py (on a PC)
  ros2 launch agrobot_telemetry telemetry.launch.py sim:=true voxel_view:=true   # + the 3D voxel map displays

Shows: robot + arm model, EKF/wheel odometry, lidar, the arm camera, SLAM/AMCL map, costmaps,
plans, AMCL particles, the Navigation 2 panel (goals, waypoints, cancel) and the MoveIt
MotionPlanning display (plan/execute, named poses, drag the camera marker). RViz only: the robot
side (sim.launch.py or hardware.launch.py) runs ros2_control, the EKF and MoveIt's move_group.
"""
import tempfile

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


VOXEL_DISPLAYS = ("Voxel obstacles", "3D voxel map")        # names (prefix) of the displays voxel_view switches on


def rviz_config_path(config: str, voxel_view: bool) -> str:
    """The RViz config to open; with voxel_view the voxel-map displays are enabled in a temporary copy."""
    if not voxel_view:
        return config
    with open(config) as f:
        cfg = yaml.safe_load(f)

    def enable(displays):
        for d in displays:
            if d.get("Class") == "rviz_common/Group":
                enable(d.get("Displays", []))
            elif d.get("Name", "").startswith(VOXEL_DISPLAYS):
                d["Enabled"] = d["Value"] = True

    enable(cfg["Visualization Manager"]["Displays"])
    out = tempfile.NamedTemporaryFile("w", suffix=".rviz", prefix="agrobot_telemetry_voxel_", delete=False)
    yaml.safe_dump(cfg, out, sort_keys=False)
    out.close()
    return out.name


def launch_rviz(context, moveit_config):
    config = rviz_config_path(LaunchConfiguration("rviz_config").perform(context),
                              LaunchConfiguration("voxel_view").perform(context).strip().lower() == "true")
    return [Node(
        package="rviz2",
        executable="rviz2",
        name="agrobot_telemetry",
        output="log",
        arguments=["-d", config],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.planning_pipelines,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
            {"use_sim_time": ParameterValue(LaunchConfiguration("sim"), value_type=bool)},
        ],
    )]


def generate_launch_description():
    # The MotionPlanning display needs the same model/kinematics/pipelines as move_group.
    moveit_config = (
        MoveItConfigsBuilder("agrobot", package_name="agrobot_moveit_config")
        .planning_pipelines(
            pipelines=["ompl", "pilz_industrial_motion_planner"],
            default_planning_pipeline="ompl")
        .to_moveit_configs()
    )

    return LaunchDescription([
        DeclareLaunchArgument("sim", default_value="false",
                              description="true when the robot side is the Gazebo simulation"),
        DeclareLaunchArgument(
            "rviz_config",
            default_value=PathJoinSubstitution(
                [FindPackageShare("agrobot_telemetry"), "rviz", "agrobot_telemetry.rviz"]),
            description="Override to use your own layout"),
        DeclareLaunchArgument("voxel_view", default_value="false",
                              description="true: show the 3D voxel map displays (agrobot_vegetable_scanner)"),
        OpaqueFunction(function=launch_rviz, kwargs={"moveit_config": moveit_config}),
    ])
