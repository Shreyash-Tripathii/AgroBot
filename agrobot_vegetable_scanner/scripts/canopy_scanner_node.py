#!/usr/bin/env python3
"""Canopy scanner: sweep, then stop and verify every vegetable (PID visual servoing, occlusion peeks, advance).

Logic: agrobot_vegetable_scanner/scanner_logic.py (see its docstring). This node wires it to ROS:
  in   /joint_states, /odometry/filtered (base speed and distance travelled), /vegetable_maturity/detections_2d,
       /camera/camera_info, TF, voxel_map (dir or voxels.npz; legacy: row_planes YAML, as the registry),
       /vegetable_maturity/frame/compressed (debug overlay only)
  out  <servo>/delta_joint_cmds (control_msgs/JointJog), /scanner/state (String),
       /scanner/pixel_error (Vector3Stamped: x = u - cx, y = v - cy, z = norm of the PROJECTED target),
       /scanner/verified and /scanner/unresolved (PointStamped, map frame: a vegetable is done),
       /speed_limit (nav2_msgs/SpeedLimit: the base is paused while centring / peeking), /scanner/debug_image/compressed
Every detection becomes a map point (camera rays x the 3D voxel map, or legacy row planes; TF at the image time); the target is that point,
projected into the image every tick with the current camera pose, so the PID runs smoothly between slow detections.
Parameters: scan_side (left | right, at run time), enabled, pause_base, pause_speed, pause_budget_s / pause_window_s,
row_planes, d_max, and the Params fields.
"""
from __future__ import annotations

import math
import threading
import time
from dataclasses import fields

import cv2
import numpy as np
import rclpy
import yaml
from control_msgs.msg import JointJog
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import PointStamped, Vector3Stamped
from moveit_msgs.srv import ServoCommandType
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray

from agrobot_vegetable_scanner.geometry import make_locator, pixel_ray, quat_to_matrix
from agrobot_vegetable_scanner.scanner_logic import ADVANCE, IBVS, PEEK, CanopyScanner, Det, Params

STATE_COLORS = {"SWEEP": (200, 200, 200), IBVS: (0, 200, 255), PEEK: (255, 120, 0), ADVANCE: (255, 0, 255)}


def rt(tf):
    tr, q = tf.transform.translation, tf.transform.rotation
    return quat_to_matrix(q.x, q.y, q.z, q.w), np.array([tr.x, tr.y, tr.z])


class ScannerNode(Node):
    def __init__(self) -> None:
        super().__init__("canopy_scanner")
        dyn = ParameterDescriptor(dynamic_typing=True)
        p = self.declare_parameter
        self.joint_names = p("joint_names", ["arm_base_yaw_joint", "arm_shoulder_pitch_joint",
                                             "arm_wrist_pitch_joint"]).value
        servo_ns = p("servo_node", "/servo_node").value
        self.rate = float(p("rate_hz", 20.0, dyn).value)
        self.row_distance = float(p("row_distance", 0.5, dyn).value)
        self.map_frame = p("map_frame", "map").value
        self.odom_frame = p("odom_frame", "odom").value
        self.camera_frame = p("camera_frame", "camera_optical_frame").value
        self.d_max = float(p("d_max", 2.0, dyn).value)
        self.locator = make_locator(p("voxel_map", "").value, p("row_planes", "").value, self.d_max,
                                    float(p("fruit_radius", 0.035).value), float(p("ground_z", 0.03).value),
                                    self.get_logger().info, float(p("fruit_size", 0.07).value),
                                    bool(p("size_fallback", True).value))
        if not self.locator.ready:
            self.get_logger().warning("no voxel map and no row planes: detections cannot be located, the arm only "
                                      "sweeps (fine while mapping)")
        self.side = p("scan_side", "left").value
        self.enabled = p("enabled", True).value
        # stop the base while centring / peeking: Nav2 speed limit (0 means "no limit" there, so a tiny value)
        self.pause_base = p("pause_base", True).value
        self.pause_speed = float(p("pause_speed", 0.001, dyn).value)
        # pause budget: keep speed * (window - budget) above Nav2's progress-checker requirement
        self.pause_budget = float(p("pause_budget_s", 50.0, dyn).value)
        self.pause_window = float(p("pause_window_s", 60.0, dyn).value)
        self.pause_log: list = []
        self.base_paused = False
        # while sweeping, cap the base speed so the sweep footprints overlap at the detector's real rate
        self.coverage_limit = p("coverage_speed_limit", True).value
        self.limit_sent = 0.0             # last speed limit published (0 = none)
        self.det_times: list = []         # arrival times of detection messages (rate estimate)
        params = Params()
        for f in fields(Params):
            if f.name == "row_distance":
                continue
            val = getattr(params, f.name)
            if isinstance(val, tuple):
                setattr(params, f.name, tuple(float(x) for x in p(f.name, [float(x) for x in val]).value))
            elif isinstance(val, int) and not isinstance(val, bool):
                setattr(params, f.name, int(p(f.name, val).value))
            else:
                setattr(params, f.name, float(p(f.name, val, dyn).value))
        self.side_yaw_abs = abs(params.side_yaw)
        self.scanner = CanopyScanner(params)
        self._apply_side()
        self.add_on_set_parameters_callback(self._on_params)

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.joints: dict | None = None
        self.base_speed = 0.0
        self.travel = 0.0
        self.last_odom_xy = None
        self.pending: list = []           # detection messages waiting to be located
        self.cam = None
        self.image_size = (640, 480)
        self.frame = None
        self.last_out = None
        self.last_dets: list[Det] = []
        self.lock = threading.Lock()

        self.create_subscription(JointState, "/joint_states", self._on_joints, 20)
        self.create_subscription(Odometry, "/odometry/filtered", self._on_odom, 10)
        self.create_subscription(Detection2DArray, "/vegetable_maturity/detections_2d", self._on_dets, 10)
        self.create_subscription(CameraInfo, "/camera/camera_info", self._on_info, qos_profile_sensor_data)
        self.create_subscription(CompressedImage, "/vegetable_maturity/frame/compressed",
                                 lambda m: setattr(self, "frame", m), 2)
        self.pub_jog = self.create_publisher(JointJog, f"{servo_ns}/delta_joint_cmds", 10)
        self.pub_state = self.create_publisher(String, "/scanner/state", 10)
        self.pub_err = self.create_publisher(Vector3Stamped, "/scanner/pixel_error", 10)
        self.pub_dbg = self.create_publisher(CompressedImage, "/scanner/debug_image/compressed", 2)
        self.pub_verified = self.create_publisher(PointStamped, "/scanner/verified", 10)
        self.pub_unresolved = self.create_publisher(PointStamped, "/scanner/unresolved", 10)
        self.pub_limit = self.create_publisher(SpeedLimit, p("speed_limit_topic", "/speed_limit").value, 10)
        # re-assert any active limit every second (a lost message must not leave the base running); never spam
        # "no limit", so other speed-limit sources are not overridden when the scanner has nothing to say
        self.create_timer(1.0, lambda: self.limit_sent > 0 and self._send_limit(self.limit_sent))
        self.cli_type = self.create_client(ServoCommandType, f"{servo_ns}/switch_command_type")
        self.cli_pause = self.create_client(SetBool, f"{servo_ns}/pause_servo")
        self.servo_ready = False
        # never command the arm before its controller runs: moveit_servo's commands would otherwise go nowhere and the
        # arm (and servo's state) start from a sagging pose; a joint can end up at its limit and servo halts for good
        self.arm_controller = p("arm_controller", "arm_controller").value
        self.cli_ctrl = self.create_client(ListControllers, f"{p('controller_manager', '/controller_manager').value}/list_controllers")
        self.arm_ready = False
        self.ctrl_future = None
        self.t_last = None
        self.create_timer(1.0 / self.rate, self._tick)
        self.create_timer(0.2, self._publish_debug)
        self.create_timer(1.0, self._setup_servo)

    # ------------------------------------------------------------------ parameters / servo / base
    def _apply_side(self) -> None:
        self.scanner.p.side_yaw = self.side_yaw_abs if self.side == "left" else -self.side_yaw_abs

    def _on_params(self, params) -> SetParametersResult:
        for prm in params:
            if prm.name == "scan_side":
                if prm.value not in ("left", "right"):
                    return SetParametersResult(successful=False, reason="scan_side must be left or right")
                self.side = prm.value
                self._apply_side()
            elif prm.name in ("enabled", "pause_base", "coverage_speed_limit"):
                key = {"coverage_speed_limit": "coverage_limit"}.get(prm.name, prm.name)
                setattr(self, key, bool(prm.value))
                if not prm.value:
                    self._set_pause(False)
            elif hasattr(self.scanner.p, prm.name):
                cur = getattr(self.scanner.p, prm.name)
                setattr(self.scanner.p, prm.name, tuple(prm.value) if isinstance(cur, tuple) else type(cur)(prm.value))
        return SetParametersResult(successful=True)

    def _arm_controller_active(self) -> bool:
        """Poll (1 Hz, from _setup_servo) until the arm controller is active."""
        if self.arm_ready:
            return True
        if self.ctrl_future is not None and self.ctrl_future.done():
            res, self.ctrl_future = self.ctrl_future.result(), None
            if res is not None and any(c.name == self.arm_controller and c.state == "active" for c in res.controller):
                self.arm_ready = True
                self.get_logger().info(f"{self.arm_controller} is active: the arm may move")
                return True
        if self.ctrl_future is None and self.cli_ctrl.service_is_ready():
            self.ctrl_future = self.cli_ctrl.call_async(ListControllers.Request())
        self.get_logger().info(f"waiting for {self.arm_controller} to be active before moving the arm",
                               throttle_duration_sec=10.0)
        return False

    def _setup_servo(self) -> None:
        if self.servo_ready or not self._arm_controller_active() or not self.cli_type.service_is_ready():
            return
        self.cli_type.call_async(ServoCommandType.Request(command_type=ServoCommandType.Request.JOINT_JOG))
        if self.cli_pause.service_is_ready():
            self.cli_pause.call_async(SetBool.Request(data=False))
        self.servo_ready = True
        self.get_logger().info("moveit_servo set to JointJog input")

    def _pause_allowed(self, t: float, want: bool) -> bool:
        """Pause only while the time paused in the last pause_window_s stays within pause_budget_s."""
        self.pause_log = [iv for iv in self.pause_log if iv[1] is None or iv[1] > t - self.pause_window]
        used = sum((t if end is None else end) - max(start, t - self.pause_window) for start, end in self.pause_log)
        allow = want and used < self.pause_budget
        if allow and not self.base_paused:
            self.pause_log.append([t, None])
        elif not allow and self.base_paused and self.pause_log:
            self.pause_log[-1][1] = t
            if want:
                self.get_logger().warning("pause budget used up: centring on the moving base")
        return allow

    def _set_pause(self, paused: bool) -> None:
        """Nav2 speed limit: pause_speed while centring / peeking, else the coverage cap while sweeping (or none)."""
        if paused != self.base_paused:
            self.get_logger().info("base paused" if paused else "base resumed")
        self.base_paused = paused
        limit = self.pause_speed if paused else (self.scanner.coverage_speed() if self.coverage_limit and self.enabled
                                                 else 0.0)
        if abs(limit - self.limit_sent) > 0.002 or (limit == 0.0) != (self.limit_sent == 0.0):
            if limit > self.pause_speed and abs(limit - self.limit_sent) > 0.005:
                self.get_logger().info(f"sweep speed cap {limit:.3f} m/s (detector {self.scanner.det_rate:.2f} Hz)")
            self._send_limit(limit)

    def _send_limit(self, limit: float) -> None:
        self.limit_sent = limit
        msg = SpeedLimit()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.percentage = False
        msg.speed_limit = limit
        self.pub_limit.publish(msg)

    # ------------------------------------------------------------------ inputs
    def _on_dets(self, m: Detection2DArray) -> None:
        self.pending.append(m)
        now = self.get_clock().now().nanoseconds * 1e-9
        self.det_times = [x for x in self.det_times if x > now - 10.0] + [now]
        if len(self.det_times) >= 3:              # messages per second over the last 10 s
            self.scanner.det_rate = (len(self.det_times) - 1) / max(1e-3, self.det_times[-1] - self.det_times[0])

    def _on_joints(self, m: JointState) -> None:
        pos = dict(zip(m.name, m.position))
        if all(n in pos for n in self.joint_names):
            self.joints = {k: pos[n] for k, n in zip(("yaw", "shoulder", "wrist"), self.joint_names)}

    def _on_odom(self, m: Odometry) -> None:
        self.base_speed = m.twist.twist.linear.x
        xy = (m.pose.pose.position.x, m.pose.pose.position.y)
        if self.last_odom_xy is not None:
            self.travel += math.dist(xy, self.last_odom_xy)
        self.last_odom_xy = xy

    def _on_info(self, m: CameraInfo) -> None:
        self.cam = (m.k[0], m.k[4], m.k[2], m.k[5])
        self.image_size = (m.width, m.height)
        hfov = 2 * math.atan2(m.width / 2, m.k[0])
        self.scanner.p.footprint_width = 2 * self.row_distance * math.tan(hfov / 2)

    def _camera_in_map(self, frame_id: str, stamp: Time | None):
        """(R, o) of the camera in the map: camera in odom at `stamp` (None = latest) x latest map <- odom."""
        t_oc = self.tf.lookup_transform(self.odom_frame, frame_id, stamp or Time())
        t_mo = self.tf.lookup_transform(self.map_frame, self.odom_frame, Time())
        r_mo, p_mo = rt(t_mo)
        r_oc, p_oc = rt(t_oc)
        return r_mo @ r_oc, r_mo @ p_oc + p_mo

    def _locate(self, m: Detection2DArray) -> list[Det] | None:
        """Detections with their map points; None while TF has not caught up with the image time yet."""
        try:
            rot, origin = self._camera_in_map(m.header.frame_id, Time.from_msg(m.header.stamp))
        except TransformException:
            return None
        dets = []
        for d in m.detections:
            score = d.results[0].hypothesis.score if d.results else 0.0
            label = d.results[0].hypothesis.class_id if d.results else ""
            u, v = d.bbox.center.position.x, d.bbox.center.position.y
            hit = self.locator.locate(origin, rot, self.cam, u, v, d.bbox.size_x, d.bbox.size_y)
            dets.append(Det(u, v, d.bbox.size_x, d.bbox.size_y, score, label,
                            tuple(float(x) for x in hit[0]) if hit else None))
        return dets

    # ------------------------------------------------------------------ control
    def _tick(self) -> None:
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        dt = 1.0 / self.rate if self.t_last is None else max(0.0, min(0.2, t - self.t_last))
        self.t_last = t
        if self.joints is None or self.cam is None or not self.enabled or not self.servo_ready:
            return
        dets = None
        while self.pending:                       # oldest first; wait (max 1 s) for TF at the image time
            located = self._locate(self.pending[0])
            if located is None:
                if (now - Time.from_msg(self.pending[0].header.stamp)).nanoseconds * 1e-9 > 1.0:
                    self.pending.pop(0)
                    continue
                break
            self.pending.pop(0)
            dets = located                        # newest located message wins
            self.last_dets = located
        try:
            cam_now = self._camera_in_map(self.camera_frame, None)
        except TransformException:
            cam_now = None
        fx, fy, cx, cy = self.cam

        def project(pt):
            if cam_now is None:
                return None
            rot, origin = cam_now
            q = rot.T @ (np.asarray(pt) - origin)
            return None if q[2] <= 0.02 else (fx * q[0] / q[2] + cx, fy * q[1] / q[2] + cy)

        out = self.scanner.tick(t, dt, self.joints, self.base_speed, self.travel, dets, project, self.cam,
                                self.image_size)
        self.last_out = out
        if out.event:
            self.get_logger().info(f"{out.state}: {out.event}")
        if out.resolved is not None:
            pt, outcome, _ = out.resolved
            msg = PointStamped()
            msg.header.stamp, msg.header.frame_id = now.to_msg(), self.map_frame
            msg.point.x, msg.point.y, msg.point.z = pt
            (self.pub_verified if outcome == "verified" else self.pub_unresolved).publish(msg)
        jog = JointJog()
        jog.header.stamp = now.to_msg()
        jog.joint_names = list(self.joint_names)
        jog.velocities = [out.velocities["yaw"], out.velocities["shoulder"], out.velocities["wrist"]]
        self.pub_jog.publish(jog)
        self.pub_state.publish(String(data=out.state))
        self._set_pause(self._pause_allowed(t, self.pause_base and out.pause_base))
        err = Vector3Stamped()
        err.header.stamp = jog.header.stamp
        if out.pixel_error:
            err.vector.x, err.vector.y = out.pixel_error
            err.vector.z = math.hypot(*out.pixel_error)
        self.pub_err.publish(err)

    # ------------------------------------------------------------------ Foxglove overlay
    def _publish_debug(self) -> None:
        frame, out = self.frame, self.last_out
        if frame is None or out is None or self.cam is None or self.pub_dbg.get_subscription_count() == 0:
            return                      # nobody watching: save the decode / draw / encode on the RPi
        img = cv2.imdecode(np.frombuffer(frame.data, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return
        fx, fy, cx, cy = self.cam
        color = STATE_COLORS.get(out.state, (255, 255, 255))
        for d in self.last_dets:
            c = (0, 220, 0) if d.conf >= self.scanner.p.high_conf_thresh else (0, 165, 255)
            p1 = (int(d.u - d.w / 2), int(d.v - d.h / 2))
            p2 = (int(d.u + d.w / 2), int(d.v + d.h / 2))
            cv2.rectangle(img, p1, p2, c, 2)
            cv2.putText(img, f"{d.label} {d.conf:.2f}", (p1[0], max(12, p1[1] - 4)), cv2.FONT_HERSHEY_SIMPLEX,
                        0.45, c, 1, cv2.LINE_AA)
        ic = (int(cx), int(cy))
        cv2.drawMarker(img, ic, color, cv2.MARKER_CROSS, 24, 2)
        if out.predicted is not None:
            pu, pv = int(out.predicted[0]), int(out.predicted[1])
            cv2.circle(img, (pu, pv), 10, color, 2)                 # where the target should be right now
            cv2.arrowedLine(img, ic, (pu, pv), color, 2, tipLength=0.15)
        cv2.rectangle(img, (0, 0), (420, 26), (0, 0, 0), -1)
        txt = f"{out.state}  {self.side}  base {'PAUSED' if self.base_paused else 'moving'}"
        if out.pixel_error:
            txt += f"  err {math.hypot(*out.pixel_error):.0f}px"
        cv2.putText(img, txt, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            msg = CompressedImage()
            msg.header = frame.header
            msg.format = "jpeg"
            msg.data = buf.tobytes()
            self.pub_dbg.publish(msg)


def main() -> None:
    # no rclpy SIGINT handler: it would shut the context down before `finally`, and the release below could not be sent
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ScannerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:          # rclpy can fail taking a message while Ctrl-C tears the context down
        if rclpy.ok():
            raise
    finally:
        if rclpy.ok():
            node._send_limit(0.0)        # never leave the base stopped or capped behind
            time.sleep(0.2)              # let the message leave before the node goes away
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
