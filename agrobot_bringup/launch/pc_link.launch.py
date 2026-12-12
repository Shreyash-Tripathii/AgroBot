#!/usr/bin/env python3
"""PC link: domain_bridge between the robot's ROS domain and the PC's, for the topics in config/pc_link_bridge.yaml
(camera -> PC, detections -> robot). Started by hardware.launch.py (pc_link:=true); on its own for tests:

  ros2 launch agrobot_bringup pc_link.launch.py [robot_domain:=<ROS_DOMAIN_ID>] [pc_domain:=77]

The PC runs the detector in pc_domain (ROS_DOMAIN_ID=77). Its DDS reaches the hardware RPi over Wi-Fi: see
config/dds/ (service/setup_dds.sh writes the files).
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    arg = lambda n: LaunchConfiguration(n).perform(context).strip()          # noqa: E731
    with open(arg("config")) as f:
        cfg = yaml.safe_load(f)
    cfg["from_domain"] = int(arg("robot_domain") or os.environ.get("ROS_DOMAIN_ID", "0") or 0)
    cfg["to_domain"] = int(arg("pc_domain"))
    if cfg["from_domain"] == cfg["to_domain"]:
        raise RuntimeError(f"pc_domain ({cfg['to_domain']}) must differ from the robot's ROS_DOMAIN_ID")
    out = tempfile.NamedTemporaryFile("w", suffix=".yaml", prefix="pc_link_", delete=False)
    yaml.safe_dump(cfg, out)
    out.close()
    return [Node(package="domain_bridge", executable="domain_bridge", name="pc_link", arguments=[out.name],
                 output="log")]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot_domain", default_value="", description="default: $ROS_DOMAIN_ID"),
        DeclareLaunchArgument("pc_domain", default_value="77"),
        DeclareLaunchArgument("config", default_value=os.path.join(
            get_package_share_directory("agrobot_bringup"), "config", "pc_link_bridge.yaml")),
        OpaqueFunction(function=launch_setup),
    ])
