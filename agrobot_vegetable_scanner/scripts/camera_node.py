#!/usr/bin/env python3
"""USB camera -> /camera/image_raw/compressed + /camera/camera_info (hardware RPi, started by hardware.launch.py).

Capture and publishing run in separate threads: the capture thread only keeps the newest frame, the publish thread
JPEG-encodes the newest one at `fps` and publishes it best effort (depth 1). A slow encode or a slow network
(the PC link) drops frames, it never adds latency. Frames are stamped with their capture time.

Parameters: source (camera index, or a video file path for tests), width, height, fourcc, fps, jpeg_quality,
v4l2_ctls ("brightness=128,gain=64"), frame_id, calibration (camera_calibration YAML; without it: C270 estimate and
a warning, 3D mapping needs a calibrated camera).
"""
from __future__ import annotations

import signal
import subprocess
import threading
import time

import cv2
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage

from agrobot_vegetable_scanner.camera import FrameGrabber, load_intrinsics
from veg_maturity.cli import _configure_usb_camera


class CameraNode(Node):
    def __init__(self) -> None:
        super().__init__("camera")
        p = self.declare_parameter
        src = str(p("source", "0").value)
        self.width, self.height = int(p("width", 640).value), int(p("height", 360).value)
        self.fps = float(p("fps", 10.0).value)
        self.quality = int(p("jpeg_quality", 70).value)
        self.frame_id = p("frame_id", "camera_optical_frame").value
        calib = p("calibration", "").value
        is_device = src.isdigit()
        self.cap = cv2.VideoCapture(int(src), cv2.CAP_V4L2) if is_device else cv2.VideoCapture(src)
        if is_device and not self.cap.isOpened():
            self.cap = cv2.VideoCapture(int(src))
        if not self.cap.isOpened():
            raise RuntimeError(f"cannot open camera '{src}'")
        if is_device:
            _configure_usb_camera(self.cap, self.width, self.height, p("fourcc", "MJPG").value)
            ctls = p("v4l2_ctls", "").value
            if ctls:
                r = subprocess.run(["v4l2-ctl", "-d", f"/dev/video{src}", "-c", ctls], capture_output=True, text=True)
                if r.returncode:
                    self.get_logger().warning(f"v4l2-ctl failed: {r.stderr.strip()}")
        self.calib = calib
        self.info = None                      # built from the first frame's real size
        self.pub_img = self.create_publisher(CompressedImage, "/camera/image_raw/compressed", qos_profile_sensor_data)
        self.pub_info = self.create_publisher(CameraInfo, "/camera/camera_info", qos_profile_sensor_data)
        clock = lambda: self.get_clock().now().nanoseconds * 1e-9          # noqa: E731
        self.grabber = FrameGrabber(self.cap.read, pace_hz=0.0 if is_device else self.fps, clock=clock)
        self.sent = 0
        self.running = True
        self.pub_thread = threading.Thread(target=self._publish_loop, daemon=True)
        self.pub_thread.start()
        self.get_logger().info(f"camera {src}: {self.width}x{self.height} @ {self.fps} Hz -> /camera/image_raw/compressed")

    def _camera_info(self, w: int, h: int) -> CameraInfo:
        k, d, calibrated = load_intrinsics(self.calib or None, w, h)
        if not calibrated:
            self.get_logger().warning("no camera calibration: using the C270 estimate. Calibrate the camera before 3D "
                                      "mapping (README: Calibrating the camera) and pass calibration:=<yaml>")
        info = CameraInfo(width=w, height=h, distortion_model="plumb_bob", d=d, k=k)
        info.header.frame_id = self.frame_id
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [k[0], 0.0, k[2], 0.0, 0.0, k[4], k[5], 0.0, 0.0, 0.0, 1.0, 0.0]
        return info

    def _publish_loop(self) -> None:
        period, last_seq, next_t = 1.0 / max(self.fps, 0.1), 0, time.monotonic()
        while self.running and rclpy.ok():
            next_t += period
            time.sleep(max(0.0, next_t - time.monotonic()))
            next_t = max(next_t, time.monotonic() - period)        # never try to catch up after a stall
            frame, t_cap, seq = self.grabber.latest()
            if frame is None or seq == last_seq:
                continue
            last_seq = seq
            ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
            if not ok:
                continue
            stamp = Time(nanoseconds=int(t_cap * 1e9)).to_msg()
            if self.info is None:
                self.info = self._camera_info(frame.shape[1], frame.shape[0])
            self.info.header.stamp = stamp
            msg = CompressedImage(format="jpeg", data=buf.tobytes())
            msg.header.stamp, msg.header.frame_id = stamp, self.frame_id
            try:
                self.pub_img.publish(msg)
                self.pub_info.publish(self.info)
            except Exception:               # context torn down by Ctrl-C mid-publish
                return
            self.sent += 1

    def release(self) -> None:
        """Stop both threads (publish first) before ROS goes away, then free the camera."""
        self.running = False
        self.pub_thread.join(timeout=2.0)
        if self.grabber.stop():
            self.cap.release()
        else:
            self.get_logger().warning('camera reader still blocked: not releasing the device (the process exits next)')


def main() -> None:
    # rclpy's own signal handler would shut ROS down at Ctrl-C while the publish thread may be inside publish()
    # (a segfault on every service stop): handle SIGINT / SIGTERM here and stop the threads first
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = CameraNode()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)          # returns regularly, so Ctrl-C is seen at once
    except KeyboardInterrupt:
        pass
    finally:
        node.release()                                     # threads stopped, camera closed
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
