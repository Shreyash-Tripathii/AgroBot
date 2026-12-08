"""Vegetable detector only (real robot): USB camera -> ONNX model -> topics, pinned to cpus at lower priority.

  ros2 launch agrobot_vegetable_scanner detector.launch.py [model:=...] [cpus:=2,3] [nice:=10]

Same as scanner.launch.py with servo / scanner / registry off. Topics: see scripts/detector_node.py.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

PKG = get_package_share_directory("agrobot_vegetable_scanner")


def generate_launch_description():
    args = ["model", "cpus", "nice"]
    defaults = {"model": os.path.join(PKG, "weights", "capsicum_416.onnx"), "cpus": "2,3", "nice": "10"}
    return LaunchDescription(
        [DeclareLaunchArgument(a, default_value=defaults[a]) for a in args] + [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(PKG, "launch", "scanner.launch.py")),
                launch_arguments=dict({a: LaunchConfiguration(a) for a in args},
                                      servo="false", scanner="false", registry="false").items())])
