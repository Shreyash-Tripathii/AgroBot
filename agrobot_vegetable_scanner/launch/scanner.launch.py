"""Crop scanner stack: vegetable detector + moveit_servo + canopy_scanner + crop_registry.

  Real robot (hardware RPi; move_group and arm_controller come from hardware.launch.py):
    ros2 launch agrobot_vegetable_scanner scanner.launch.py
  Simulation (sim.launch.py running; used by sim_validation.launch.py):
    ros2 launch agrobot_vegetable_scanner scanner.launch.py sim:=true

Arguments: sim, detector, servo, scanner, registry (true/false each), scanner_enabled, scan_side (left|right), row_planes (YAML,
default row_planes.yaml / row_planes_sim.yaml), data_dir (registry database + snapshots), model (detector ONNX,
real robot), cpus / nice (the detector's cores and priority on the RPi, so ros2_control is not starved).
"""
import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

PKG = get_package_share_directory("agrobot_vegetable_scanner")


def flag(context, name):
    return LaunchConfiguration(name).perform(context).lower() in ("1", "true", "yes", "on")


def launch_setup(context, *args, **kwargs):
    sim = flag(context, "sim")
    st = {"use_sim_time": sim}
    planes = LaunchConfiguration("row_planes").perform(context) or os.path.join(
        PKG, "config", "row_planes_sim.yaml" if sim else "row_planes.yaml")
    data_dir = LaunchConfiguration("data_dir").perform(context)
    scanner_yaml = os.path.join(PKG, "config", "scanner.yaml")
    actions = []

    if flag(context, "detector"):
        if sim:   # Gazebo camera image -> OpenCV colour detector (no model weights needed)
            det_params = {"source": -1, "image_topic": "/camera/image_raw", "backend": "opencv",
                          "config": os.path.join(PKG, "config", "vegetables_sim.yaml"), "stream_fps": 10.0,
                          # behave like the ONNX model on the RPi: ~1 Hz, 0.6 s inference, misses, noisy confidence
                          "max_rate_hz": 1.0, "extra_latency_s": 0.6, "drop_prob": 0.25, "conf_noise": 0.06}
            prefix, env = None, {}
        else:     # USB camera on the RPi -> ONNX model, pinned and niced (see the README)
            det_params = {"source": 0, "backend": "onnx", "imgsz": 416,
                          "model": LaunchConfiguration("model").perform(context),
                          "cam_width": 640, "cam_height": 360, "cam_fourcc": "MJPG", "stream_fps": 15.0,
                          "v4l2_ctls": "brightness=128,gain=64,backlight_compensation=0",
                          "json_out": os.path.expanduser("~/vegetable_live_report.json")}
            prefix = (f"taskset -c {LaunchConfiguration('cpus').perform(context)} "
                      f"nice -n {LaunchConfiguration('nice').perform(context)}")
            env = {"OMP_NUM_THREADS": "2", "VEG_ORT_THREADS": "2"}
        actions.append(Node(package="agrobot_vegetable_scanner", executable="detector_node.py",
                            name="vegetable_detector", output="screen", prefix=prefix,
                            additional_env=env, parameters=[det_params, st]))

    if flag(context, "servo"):
        moveit_config = MoveItConfigsBuilder("agrobot", package_name="agrobot_moveit_config").to_moveit_configs()
        with open(os.path.join(PKG, "config", "servo.yaml")) as f:   # plain {moveit_servo: {...}} dict
            servo = yaml.safe_load(f)
        actions.append(Node(package="moveit_servo", executable="servo_node", name="servo_node", output="screen",
                            parameters=[moveit_config.to_dict(), servo, st]))

    if flag(context, "scanner"):
        actions.append(Node(package="agrobot_vegetable_scanner", executable="canopy_scanner_node.py",
                            name="canopy_scanner", output="screen",
                            parameters=[scanner_yaml, {"scan_side": LaunchConfiguration("scan_side"),
                                                       "row_planes": planes,
                                                       "enabled": flag(context, "scanner_enabled")}, st]))
    if flag(context, "registry"):
        reg = {"row_planes": planes}
        if data_dir:
            reg["data_dir"] = data_dir
        actions.append(Node(package="agrobot_vegetable_scanner", executable="crop_registry_node.py",
                            name="crop_registry", output="screen", parameters=[scanner_yaml, reg, st]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("sim", default_value="false"),
        DeclareLaunchArgument("detector", default_value="true"),
        DeclareLaunchArgument("servo", default_value="true"),
        DeclareLaunchArgument("scanner", default_value="true"),
        DeclareLaunchArgument("registry", default_value="true"),
        DeclareLaunchArgument("scanner_enabled", default_value="true",
                              description="false: the scanner waits until /canopy_scanner enabled is set (row_scan_mission)"),
        DeclareLaunchArgument("scan_side", default_value="left"),
        DeclareLaunchArgument("row_planes", default_value=""),
        DeclareLaunchArgument("data_dir", default_value=""),
        DeclareLaunchArgument("model", default_value=os.path.join(PKG, "weights", "capsicum_416.onnx")),
        DeclareLaunchArgument("cpus", default_value="2,3"),
        DeclareLaunchArgument("nice", default_value="10"),
        OpaqueFunction(function=launch_setup),
    ])
