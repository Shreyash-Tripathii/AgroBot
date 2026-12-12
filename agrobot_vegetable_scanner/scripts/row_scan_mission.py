#!/usr/bin/env python3
"""Row scan mission: Nav2 drives along a row while the canopy scanner sweeps / centres (IBVS) / peeks and the crop
registry fills its database, then drives back, prints how many vegetables were found and exits.

Two ways to say where to drive:
  row_length > 0  (real robot, row_scan.launch.py): from where the robot stands, `row_length` metres straight ahead
                  (its current heading), then turn round and back to the start. With scan_side left it scans the
                  row on its left on the way out and the other row on the way back.
  row_length = 0  (simulation, sim_validation.launch.py): start_x -> end_x along lane_y in the map, and back.

Before it moves it checks that Nav2 runs in LOCALIZATION mode: /autonomy_manager/mode (when autonomy_manager runs) is
"localization", slam_toolbox is not running, the localizer (emra_localizer or amcl) and bt_navigator are active and
map -> base_footprint exists; with require_detector, the vegetable detector must be publishing. The scanner
(/canopy_scanner, parameter `enabled`) is switched on for the drive and off afterwards, and a `speed` other than 0 is
set on Nav2 for the drive and restored afterwards.

  ros2 run agrobot_vegetable_scanner row_scan_mission.py --ros-args -p row_length:=5.0
Parameters: row_length, start_x, end_x, lane_y, speed (m/s, 0 = keep Nav2's; the scanner caps the speed anyway),
localizer (auto | emra_localizer | amcl), check_localization, require_detector, scanner_node, db, report,
validate (validate_run.py against the simulation ground truth; false on the real robot).
"""
from __future__ import annotations

import math
import os
import sqlite3
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rcl_interfaces.msg import Parameter as ParamMsg
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

DETECTIONS = "/vegetable_maturity/detections"


class MissionError(RuntimeError):
    pass


def pose(nav: BasicNavigator, x: float, y: float, yaw: float) -> PoseStamped:
    p = PoseStamped()
    p.header.frame_id = "map"
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


def _value(v) -> ParameterValue:
    pv = ParameterValue()
    if isinstance(v, bool):
        pv.type, pv.bool_value = ParameterType.PARAMETER_BOOL, v
    elif isinstance(v, (list, tuple)):
        pv.type, pv.double_array_value = ParameterType.PARAMETER_DOUBLE_ARRAY, [float(x) for x in v]
    else:
        pv.type, pv.double_value = ParameterType.PARAMETER_DOUBLE, float(v)
    return pv


def _call(nav: BasicNavigator, cli, req, timeout: float = 5.0):
    if not cli.wait_for_service(timeout_sec=timeout):
        return None
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(nav, fut, timeout_sec=timeout)
    return fut.result()


def set_params(nav: BasicNavigator, node: str, values: dict) -> bool:
    req = SetParameters.Request(parameters=[ParamMsg(name=k, value=_value(v)) for k, v in values.items()])
    res = _call(nav, nav.create_client(SetParameters, f"{node}/set_parameters"), req)
    if res is None:
        nav.get_logger().warning(f"{node}: no parameter service")
        return False
    bad = [r.reason for r in res.results if not r.successful]
    nav.get_logger().info(f"{node}: set {values}" + (f" (rejected: {bad})" if bad else ""))
    return not bad


def get_params(nav: BasicNavigator, node: str, names: list) -> dict:
    res = _call(nav, nav.create_client(GetParameters, f"{node}/get_parameters"), GetParameters.Request(names=names))
    if res is None:
        return {}
    out = {}
    for n, v in zip(names, res.values):
        if v.type == ParameterType.PARAMETER_DOUBLE:
            out[n] = v.double_value
        elif v.type == ParameterType.PARAMETER_DOUBLE_ARRAY:
            out[n] = list(v.double_array_value)
    return out


def lifecycle_active(nav: BasicNavigator, node: str) -> bool:
    res = _call(nav, nav.create_client(GetState, f"/{node}/get_state"), GetState.Request(), timeout=3.0)
    return res is not None and res.current_state.label == "active"


def check_localization(nav: BasicNavigator, localizer: str, require_detector: bool) -> tuple:
    """Raise MissionError unless Nav2 runs in localization mode. Returns (localizer, (x, y, yaw) of the robot)."""
    mode = []
    nav.create_subscription(String, "/autonomy_manager/mode", lambda m: mode.append(m.data),
                            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                       reliability=ReliabilityPolicy.RELIABLE))
    tf = Buffer()
    listener = TransformListener(tf, nav)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 4.0:            # discovery + the latched mode
        rclpy.spin_once(nav, timeout_sec=0.2)
    if mode and mode[-1] != "localization":
        raise MissionError(f"autonomy_manager is in '{mode[-1]}' mode: start LOCALIZATION first (Foxglove "
                           "'Localization' button, or autonomy*.launch.py mode:=localization)")
    names = {n.lstrip("/") for n, _ in nav.get_node_names_and_namespaces()}
    if "slam_toolbox" in names:
        raise MissionError("slam_toolbox is running: Nav2 is in MAPPING mode. Stop it and start localization")
    if localizer == "auto":
        localizer = next((n for n in ("emra_localizer", "amcl") if n in names), "")
        if not localizer:
            raise MissionError("no localizer running (emra_localizer / amcl): start localization first")
    for node in (localizer, "bt_navigator"):
        if not lifecycle_active(nav, node):
            raise MissionError(f"{node} is not active: Nav2 localization is not up yet")
    t0 = time.monotonic()
    while True:
        try:
            tr = tf.lookup_transform("map", "base_footprint", Time()).transform
            break
        except TransformException:
            if time.monotonic() - t0 > 10.0:
                raise MissionError("no map -> base_footprint transform: the robot is not localized yet "
                                   "(give it a pose: Foxglove / RViz 2D Pose Estimate)")
            rclpy.spin_once(nav, timeout_sec=0.2)
    if require_detector and nav.count_publishers(DETECTIONS) == 0:
        raise MissionError(f"nothing publishes {DETECTIONS}: start the detector on the hardware RPi "
                           "(ros2 launch agrobot_vegetable_scanner detector.launch.py)")
    listener.unregister()        # only needed for this check: decoding /tf in Python all run costs half an RPi core
    q = tr.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    mode_txt = f"autonomy_manager mode '{mode[-1]}', " if mode else ""
    nav.get_logger().info(f"localization OK: {mode_txt}{localizer} + bt_navigator active, robot at "
                          f"({tr.translation.x:.2f}, {tr.translation.y:.2f}, {math.degrees(yaw):.0f} deg)")
    return localizer, (tr.translation.x, tr.translation.y, yaw)


def check_scanner_stack(nav: BasicNavigator, scanner: str, timeout: float = 20.0) -> None:
    """Refuse to drive unless the scanner, the registry and moveit_servo are up (a node that died at startup would
    otherwise leave the robot driving a row with the arm still and nothing recorded)."""
    need = {scanner.lstrip("/"): "the canopy scanner (arm sweep + IBVS)", "crop_registry": "the crop registry (database)",
            "servo_node": "moveit_servo (moves the arm)"}
    t0 = time.monotonic()
    while True:
        names = {n.lstrip("/") for n, _ in nav.get_node_names_and_namespaces()}
        missing = [f"{n}: {what}" for n, what in need.items() if n not in names]
        if not missing:
            return
        if time.monotonic() - t0 > timeout:
            raise MissionError("not running: " + "; ".join(missing) + ". They probably crashed at startup: read the "
                               "launch output above (an ImportError, a missing package) and fix it first")
        rclpy.spin_once(nav, timeout_sec=0.5)


def drive(nav: BasicNavigator, goal: PoseStamped, label: str) -> bool:
    nav.get_logger().info(f"driving: {label}")
    nav.goToPose(goal)
    while not nav.isTaskComplete():
        rclpy.spin_once(nav, timeout_sec=0.5)
    ok = nav.getResult() == TaskResult.SUCCEEDED
    nav.get_logger().info(f"{label}: {'reached' if ok else 'FAILED'}")
    return ok


def max_id(db: str) -> int:
    if not os.path.isfile(db):
        return 0
    with sqlite3.connect(db) as c:
        try:
            return int(c.execute("SELECT COALESCE(MAX(id), 0) FROM vegetables").fetchone()[0])
        except sqlite3.OperationalError:
            return 0


def count(db: str, after_id: int) -> dict:
    """Vegetables registered by this run (id > after_id)."""
    if not os.path.isfile(db):
        return {"total": 0, "confirmed": 0, "candidates": 0, "needs_review": 0, "by_type": {}, "by_maturity": {}}
    with sqlite3.connect(db) as c:
        rows = c.execute("SELECT veg_type, maturity, confirmed, needs_review FROM vegetables WHERE id > ?",
                         (after_id,)).fetchall()
    conf = [r for r in rows if r[2]]
    tally = lambda key: {k: sum(1 for r in conf if r[key] == k) for k in sorted({r[key] for r in conf})}
    return {"total": len(rows), "confirmed": len(conf), "candidates": len(rows) - len(conf),
            "needs_review": sum(1 for r in rows if r[3]), "by_type": tally(0), "by_maturity": tally(1)}


def main() -> int:
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # Ctrl-C reaches the KeyboardInterrupt cleanup below
    nav = BasicNavigator("row_scan_mission")
    p = nav.declare_parameter
    row_length = float(p("row_length", 0.0).value)
    speed = float(p("speed", 0.0).value)
    start_x, end_x, lane_y = p("start_x", 0.3).value, p("end_x", 5.9).value, p("lane_y", 0.0).value
    from agrobot_navigation.paths import data_dir as ws_data
    db = os.path.expanduser(p("db", ws_data("crop_registry", "sim", "crop_registry.db")).value)
    report = os.path.expanduser(p("report", ws_data("crop_registry", "sim", "validation_report.json")).value)
    validate = p("validate", True).value
    scanner = p("scanner_node", "/canopy_scanner").value
    log = nav.get_logger()
    ok, restore, scanning = False, [], False
    id0 = max_id(db)                  # vegetables registered before this run are not counted
    try:
        if p("check_localization", True).value:
            localizer, (x0, y0, yaw0) = check_localization(nav, p("localizer", "auto").value,
                                                           p("require_detector", True).value)
        else:
            localizer, (x0, y0, yaw0) = p("localizer", "auto").value, (start_x, lane_y, 0.0)
        nav.waitUntilNav2Active(localizer=localizer if localizer != "auto" else "emra_localizer")
        if speed > 0:    # scanning speed for the drive; the old values are put back afterwards
            for node, vals in (("/controller_server", {"FollowPath.max_vel_x": speed, "FollowPath.max_speed_xy": speed}),
                               ("/velocity_smoother", {"max_velocity": [speed, 0.0, 1.0],
                                                       "min_velocity": [-speed, 0.0, -1.0]})):
                old = get_params(nav, node, list(vals))
                if set_params(nav, node, vals) and old:
                    restore.append((node, old))
        check_scanner_stack(nav, scanner)
        scanning = set_params(nav, scanner, {"enabled": True})
        if not scanning:
            raise MissionError(f"could not switch on {scanner} (no parameter service or it was rejected)")
        if row_length > 0:
            out = pose(nav, x0 + row_length * math.cos(yaw0), y0 + row_length * math.sin(yaw0), yaw0)
            back = pose(nav, x0, y0, yaw0 + math.pi)
            label = f"{row_length:.2f} m along the row"
        else:
            out, back, label = pose(nav, end_x, lane_y, 0.0), pose(nav, start_x, lane_y, math.pi), "up the lane"
        t0 = time.monotonic()
        ok = drive(nav, out, label)
        if not ok:
            log.warning("did not reach the end of the row: returning to the start anyway")
        ok = drive(nav, back, "back to the start (scanning the other row)") and ok
        log.info(f"mission {'complete' if ok else 'INCOMPLETE'} in {time.monotonic() - t0:.0f} s wall")
    except MissionError as e:
        log.error(f"NOT STARTED: {e}")
        return 2
    except KeyboardInterrupt:
        log.warning("interrupted: cancelling the drive")
        nav.cancelTask()
    finally:
        if scanning:
            set_params(nav, scanner, {"enabled": False})
        for node, old in restore:
            set_params(nav, node, old)
    time.sleep(6.0)   # last detections reach the registry, which then folds partial views into their fruit
    c = count(db, id0)
    # confirmed (seen >= 3 times) is the count to trust: a candidate seen once or twice can be a second, partial
    # view of a fruit that is already in the list
    lines = [f"ROW SCAN {'COMPLETE' if ok else 'INCOMPLETE'}: {c['confirmed']} vegetable(s) counted (confirmed)",
             f"  + {c['candidates']} unconfirmed candidate(s) (seen < 3 times), {c['total']} registered in all; "
             f"{c['needs_review']} flagged for review (could not be verified up close)",
             f"  confirmed by type: {c['by_type'] or '-'}   by maturity: {c['by_maturity'] or '-'}",
             f"  database: {db}"]
    print("\n" + "\n".join(lines) + "\n", flush=True)
    nav.destroy_node()
    rclpy.shutdown()
    if not validate:
        return 0 if ok else 1
    script = os.path.join(os.path.dirname(os.path.abspath(__file__)), "validate_run.py")
    return subprocess.call([sys.executable, script, "--db", db, "--json", report])


if __name__ == "__main__":
    sys.exit(main())
