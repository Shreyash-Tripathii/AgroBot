"""Offline re-localisation of a survey against its final map (undoes slam_toolbox's loop-closure jumps).

slam_toolbox publishes map -> odom as it is at the time; a later loop closure corrects the map and the pose graph, but
the bag keeps the old map -> odom for everything recorded before the closure, so those frames would be placed where
the map used to be. Here the bag's /scan, /tf (odometry, arm), /tf_static and /odometry/filtered are played back
(sim time) into map_server (the saved final map) + the EMRA localizer, started at the recorded pose of the first scan
(the map frame starts where mapping started, so the localizer only tracks: no global search), and its pose output
(/amcl_pose, stamped with the scan time) is collected. bag_io.load_survey(poses="relocalize") turns those poses into
map -> odom.

Everything runs in a private ROS domain restricted to this machine, so a running simulation or robot is not touched.
"""
from __future__ import annotations

import os
import random
import signal
import subprocess
import threading
import time

import numpy as np
import rclpy.time
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from tf2_ros import Buffer, TransformException

from .bag_io import open_bag, stamp_ns, tf_to_matrix


def initial_pose(bag: str, map_frame: str = "map", base_frame: str = "base_footprint", scan_topic: str = "/scan"):
    """(stamp ns, x, y, yaw) of base_frame in map_frame at the first scan that has TF, from the recorded TF."""
    buf = Buffer(cache_time=Duration(seconds=10 ** 6))
    reader, types = open_bag(bag)
    if scan_topic not in types:
        raise RuntimeError(f"no {scan_topic} in the bag: record the survey with mapping record:=true (it records "
                           "/scan since the re-localisation was added)")
    scans = []
    while reader.has_next():
        name, data, _ = reader.read_next()
        if name in ("/tf", "/tf_static"):
            for t in deserialize_message(data, get_message(types[name])).transforms:
                (buf.set_transform_static if name == "/tf_static" else buf.set_transform)(t, "bag")
        elif name == scan_topic:
            scans.append(stamp_ns(deserialize_message(data, get_message(types[name])).header.stamp))
    for ns in scans:
        try:
            T = tf_to_matrix(buf.lookup_transform(map_frame, base_frame, rclpy.time.Time(nanoseconds=ns)))
        except TransformException:
            continue
        return ns, float(T[0, 3]), float(T[1, 3]), float(np.arctan2(T[1, 0], T[0, 0])), buf
    raise RuntimeError(f"no {map_frame} -> {base_frame} at any scan stamp in the bag")


def recorded_shift(buf: Buffer, poses: np.ndarray, map_frame: str = "map", base_frame: str = "base_footprint") -> dict:
    """How far the re-localised base poses are from the recorded (slam_toolbox at the time) ones."""
    d = []
    for ns, x, y, _ in poses:
        try:
            T = tf_to_matrix(buf.lookup_transform(map_frame, base_frame, rclpy.time.Time(nanoseconds=int(ns))))
        except TransformException:
            continue
        d.append(np.hypot(T[0, 3] - x, T[1, 3] - y))
    if not d:
        return {}
    return {"shift_vs_recorded_mean_cm": round(float(np.mean(d)) * 100, 2),
            "shift_vs_recorded_max_cm": round(float(np.max(d)) * 100, 2)}


def _stop(procs: list) -> None:
    for p in procs:                     # each child is its own process group (start_new_session)
        if p.poll() is None:
            os.killpg(p.pid, signal.SIGINT)
    t0 = time.time()
    while time.time() - t0 < 8 and any(p.poll() is None for p in procs):
        time.sleep(0.2)
    for p in procs:
        if p.poll() is None:
            os.killpg(p.pid, signal.SIGKILL)


def relocalize(bag: str, map_yaml: str, params: str, out_csv: str, rate: float = 1.0, log=print) -> tuple:
    """Replay `bag` against `map_yaml` with the EMRA localizer (`params`: a file with an emra_localizer section).
    Writes out_csv (stamp_ns, x, y, yaw) and returns (poses N x 4, stats)."""
    t_ns, x0, y0, yaw0, buf = initial_pose(bag)
    log(f"relocalize: start pose ({x0:.2f}, {y0:.2f}, {np.degrees(yaw0):.0f} deg) from the recording")
    domain = random.choice([d for d in range(70, 100) if str(d) != os.environ.get("ROS_DOMAIN_ID")])
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
    logdir = os.path.join(os.path.dirname(out_csv), "relocalize_logs")
    os.makedirs(logdir, exist_ok=True)

    def start(name, cmd):
        f = open(os.path.join(logdir, f"{name}.log"), "w")
        return subprocess.Popen(cmd, env=env, stdout=f, stderr=subprocess.STDOUT, start_new_session=True)

    sim = ["-p", "use_sim_time:=true"]
    procs = [
        start("map_server", ["ros2", "run", "nav2_map_server", "map_server", "--ros-args", "-p",
                             f"yaml_filename:={map_yaml}"] + sim),
        start("emra_localizer", ["ros2", "run", "agrobot_emra_localization", "emra_localizer", "--ros-args",
                                 "--params-file", params] + sim + [
                                 "-p", "publish_tf:=false",            # the bag's map -> odom stays the only one
                                 "-p", "clear_costmaps_on_fix:=false", "-p", "set_initial_pose:=true",
                                 "-p", f"initial_pose.x:={x0}", "-p", f"initial_pose.y:={y0}",
                                 "-p", f"initial_pose.yaw:={yaw0}"]),
        start("lifecycle", ["ros2", "run", "nav2_lifecycle_manager", "lifecycle_manager", "--ros-args",
                            "-p", "autostart:=true", "-p", "node_names:=['map_server','emra_localizer']"] + sim),
    ]
    poses: list = []
    try:
        import rclpy
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from lifecycle_msgs.srv import GetState
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy

        ctx = rclpy.Context()
        rclpy.init(context=ctx, domain_id=domain)
        node = rclpy.create_node("relocalize_capture", context=ctx)

        def on_pose(m):
            q = m.pose.pose.orientation
            poses.append((stamp_ns(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y,
                          float(np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))))

        node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", on_pose,
                                 QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE))
        ex = SingleThreadedExecutor(context=ctx)
        ex.add_node(node)
        spin = threading.Thread(target=ex.spin, daemon=True)
        spin.start()
        cli = node.create_client(GetState, "/emra_localizer/get_state")
        t0 = time.time()
        active = False
        while time.time() - t0 < 60 and not active:
            if cli.wait_for_service(timeout_sec=1.0):
                fut = cli.call_async(GetState.Request())
                while not fut.done() and time.time() - t0 < 60:
                    time.sleep(0.1)
                active = fut.done() and fut.result().current_state.label == "active"
            time.sleep(0.5)
        if not active:
            raise RuntimeError(f"emra_localizer did not become active (logs: {logdir})")
        log(f"relocalize: localizer active, replaying the bag at {rate}x (domain {domain}) ...")
        play = start("bag_play", ["ros2", "bag", "play", bag, "--clock", "100", "-r", str(rate),
                                  "--topics", "/scan", "/tf", "/tf_static", "/odometry/filtered"])
        procs.append(play)
        play.wait()
        time.sleep(2.0)                                  # last scans through the localizer
        ex.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=ctx)
    finally:
        _stop(procs)
    if len(poses) < 2:
        raise RuntimeError(f"the localizer produced {len(poses)} poses (logs: {logdir})")
    arr = np.array(sorted(poses), dtype=np.float64)
    np.savetxt(out_csv, arr, fmt=["%d", "%.5f", "%.5f", "%.6f"], delimiter=",", header="stamp_ns,x,y,yaw")
    stats = {"relocalized_poses": int(len(arr)), **recorded_shift(buf, arr)}
    log(f"relocalize: {stats}")
    return arr, stats


def load_poses(csv: str) -> np.ndarray:
    return np.atleast_2d(np.loadtxt(csv, delimiter=",", comments="#"))
