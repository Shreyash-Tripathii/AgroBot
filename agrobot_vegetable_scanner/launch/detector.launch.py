"""Vegetable detector only.

  On the PC (normal): the robot's camera stream over the PC link -> ONNX model -> detections back to the robot
    ROS_DOMAIN_ID=77 ros2 launch agrobot_vegetable_scanner detector.launch.py image_topic:=/camera/image_raw/compressed model:=<onnx>
  Better on a PC with a GPU: a full YOLOE model, model:=<workspace>/data/models/yoloe-26l/yoloe-26l-seg.pt
  On the hardware RPi (old way): USB camera -> ONNX model, pinned to cpus at lower priority
    ros2 launch agrobot_vegetable_scanner detector.launch.py [model:=...] [cpus:=2,3] [nice:=10]
  Simulation stand-in for the PC: sim:=true image_topic:=/camera/image_raw/compressed (OpenCV colour detector)

Same as scanner.launch.py with servo / scanner / registry off. Topics: see scripts/detector_node.py.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

PKG = get_package_share_directory("agrobot_vegetable_scanner")
from agrobot_navigation.paths import data_dir as ws_data  # noqa: E402


def generate_launch_description():
    args = ["model", "cpus", "nice", "image_topic", "sim"]
    defaults = {"model": ws_data("models", "capsicum_416.onnx"), "cpus": "2,3", "nice": "10",
                "image_topic": "", "sim": "false"}
    return LaunchDescription(
        [DeclareLaunchArgument(a, default_value=defaults[a]) for a in args] + [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(PKG, "launch", "scanner.launch.py")),
                launch_arguments=dict({a: LaunchConfiguration(a) for a in args},
                                      servo="false", scanner="false", registry="false").items())])
