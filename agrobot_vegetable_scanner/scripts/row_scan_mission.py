#!/usr/bin/env python3
"""Simulation mission: Nav2 drives the robot slowly up the lane and back while the scanner sweeps, then
validate_run.py scores the registry against the ground truth.

Out along +x the left row (y > 0) is on the robot's left; on the way back (heading -x) the right row is. The
scanner therefore always scans its LEFT side and sees both rows once.

  ros2 run agrobot_vegetable_scanner row_scan_mission.py --ros-args -p use_sim_time:=true
Parameters: speed (m/s, default 0.12), start_x, end_x, lane_y, db, report, validate (default true; false = skip the
validate_run.py scoring, which only makes sense in the simulation with its ground truth).
"""
from __future__ import annotations

import math
import os
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rcl_interfaces.msg import Parameter as ParamMsg
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters


def pose(nav: BasicNavigator, x: float, y: float, yaw: float) -> PoseStamped:
    p = PoseStamped()
    p.header.frame_id = "map"
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


def set_params(nav: BasicNavigator, node: str, values: dict) -> None:
    cli = nav.create_client(SetParameters, f"{node}/set_parameters")
    if not cli.wait_for_service(timeout_sec=5.0):
        nav.get_logger().warning(f"{node}: no parameter service")
        return
    req = SetParameters.Request()
    for k, v in values.items():
        pv = ParameterValue()
        if isinstance(v, list):
            pv.type, pv.double_array_value = ParameterType.PARAMETER_DOUBLE_ARRAY, [float(x) for x in v]
        else:
            pv.type, pv.double_value = ParameterType.PARAMETER_DOUBLE, float(v)
        req.parameters.append(ParamMsg(name=k, value=pv))
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(nav, fut, timeout_sec=5.0)
    bad = [r.reason for r in (fut.result().results if fut.result() else []) if not r.successful]
    nav.get_logger().info(f"{node}: set {list(values)}" + (f" (rejected: {bad})" if bad else ""))


def drive(nav: BasicNavigator, goal: PoseStamped, label: str) -> bool:
    nav.get_logger().info(f"driving: {label}")
    nav.goToPose(goal)
    while not nav.isTaskComplete():
        rclpy.spin_once(nav, timeout_sec=0.5)
    ok = nav.getResult() == TaskResult.SUCCEEDED
    nav.get_logger().info(f"{label}: {'reached' if ok else 'FAILED'}")
    return ok


def main() -> int:
    rclpy.init()
    nav = BasicNavigator("row_scan_mission")
    p = nav.declare_parameter
    speed = p("speed", 0.12).value
    start_x, end_x, lane_y = p("start_x", 0.3).value, p("end_x", 5.9).value, p("lane_y", 0.0).value
    db = os.path.expanduser(p("db", "~/agrobot_crop_registry/sim/crop_registry.db").value)
    report = os.path.expanduser(p("report", "~/agrobot_crop_registry/sim/validation_report.json").value)
    validate = p("validate", True).value
    nav.waitUntilNav2Active(localizer=p("localizer", "amcl").value)     # "emra_localizer" with the EMRA stack
    # scanning speed: slow enough for the sweep to cover the canopy (sim defaults are 0.5 m/s)
    set_params(nav, "/controller_server", {"FollowPath.max_vel_x": speed, "FollowPath.max_speed_xy": speed})
    set_params(nav, "/velocity_smoother", {"max_velocity": [speed, 0.0, 1.0], "min_velocity": [-speed, 0.0, -1.0]})
    t0 = time.monotonic()
    ok = drive(nav, pose(nav, end_x, lane_y, 0.0), "up the lane (scanning the left row)")
    ok = drive(nav, pose(nav, start_x, lane_y, math.pi), "back down the lane (scanning the right row)") and ok
    nav.get_logger().info(f"mission {'complete' if ok else 'INCOMPLETE'} in {time.monotonic() - t0:.0f} s wall")
    time.sleep(3.0)   # last detections reach the registry
    nav.destroy_node()
    rclpy.shutdown()
    if not validate:
        return 0 if ok else 1
    script = os.path.join(os.path.dirname(os.path.abspath(__file__)), "validate_run.py")
    return subprocess.call([sys.executable, script, "--db", db, "--json", report])


if __name__ == "__main__":
    sys.exit(main())
