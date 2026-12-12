#!/usr/bin/env python3
"""Vegetable detector node: veg_maturity pipeline (detection + colour maturity) on a camera or an image topic.

Input (one of):
  camera mode   source >= 0: a USB camera (/dev/video<source>) opened here (real robot). Also publishes
                /camera/camera_info from the intrinsics parameters, scaled to the capture size.
  topic mode    source < 0: subscribe image_topic: sensor_msgs/Image (e.g. Gazebo's /camera/image_raw), or
                CompressedImage when it ends in /compressed (e.g. the robot's /camera/image_raw/compressed over the
                PC link). Compressed frames are only stored by the callback and decoded in the inference thread,
                so the subscription never blocks and stale frames are skipped, never queued.

The newest frame is processed in a separate thread, so the camera feed never waits for the model.

Outputs:
  /vegetable_maturity/detections_2d   vision_msgs/Detection2DArray, one per inference, stamped with the frame time
                                      (results[0].hypothesis.class_id = vegetable, score = detector confidence,
                                      detection.id = maturity stage)
  /vegetable_maturity/detections      std_msgs/String, the pipeline's JSON (+ "stamp")
  /vegetable_maturity/frame/compressed  the exact frame each inference used (JPEG), for snapshots / overlays
  /vegetable_maturity/image/compressed  annotated live feed at stream_fps
"""
from __future__ import annotations

import json
import subprocess
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from veg_maturity.cli import _configure_usb_camera, _write_json_atomic
from veg_maturity.pipeline import VegetableMaturityPipeline
from veg_maturity.visualize import annotate_frame


def jpeg(img: np.ndarray, stamp, frame_id: str, quality: int) -> CompressedImage | None:
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not ok:
        return None
    msg = CompressedImage()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.format = "jpeg"
    msg.data = buf.tobytes()
    return msg


class DetectorNode(Node):
    def __init__(self) -> None:
        super().__init__("vegetable_detector")
        dyn = ParameterDescriptor(dynamic_typing=True)
        p = self.declare_parameter
        source = p("source", 0).value
        backend = p("backend", "onnx").value
        model = p("model", "").value
        config = p("config", "").value                  # vegetables.yaml (empty = the package default)
        vegetables = [v for v in p("vegetables", "").value.split(",") if v]
        imgsz = p("imgsz", 416).value
        conf = float(p("conf", 0.25, dyn).value)
        cam = (p("cam_width", 640).value, p("cam_height", 360).value, p("cam_fourcc", "MJPG").value)
        ctls = p("v4l2_ctls", "").value               # e.g. "brightness=128,gain=64"; empty = leave the camera
        self.stream_period = 1.0 / max(0.1, float(p("stream_fps", 15.0, dyn).value))
        self.json_out = p("json_out", "").value
        self.publish_image = p("publish_image", True).value
        self.jpeg_quality = p("jpeg_quality", 80).value
        self.frame_id = p("frame_id", "camera_optical_frame").value
        # simulation only: make the fast sim detector behave like the model on a Raspberry Pi
        self.max_rate = float(p("max_rate_hz", 0.0, dyn).value)        # 0 = as fast as possible
        self.extra_latency = float(p("extra_latency_s", 0.0, dyn).value)  # added "inference time" before publishing
        self.drop_prob = float(p("drop_prob", 0.0, dyn).value)          # each detection is missed with this chance
        self.conf_noise = float(p("conf_noise", 0.0, dyn).value)        # sigma of gaussian noise on the confidence
        self.rng = np.random.default_rng(int(p("seed", 0).value))
        # camera mode only: intrinsics at calib_width x calib_height, scaled to the capture size
        self.calib = [float(p(n, d, dyn).value) for n, d in (("fx", 545.0), ("fy", 545.0), ("cx", 320.0),
                      ("cy", 240.0), ("calib_width", 640.0), ("calib_height", 480.0))]

        self.pipeline = VegetableMaturityPipeline(
            backend=backend, model_path=model or None, imgsz=imgsz, conf=conf,
            config_path=config or None, vegetables=vegetables or None)

        self.pub_det = self.create_publisher(String, "/vegetable_maturity/detections", 10)
        self.pub_det2d = self.create_publisher(Detection2DArray, "/vegetable_maturity/detections_2d", 10)
        self.pub_frame = self.create_publisher(CompressedImage, "/vegetable_maturity/frame/compressed", 2)
        self.pub_img = self.create_publisher(CompressedImage, "/vegetable_maturity/image/compressed", 1)

        self.lock = threading.Lock()
        self.frame = None                # (bgr, stamp)
        self.frame_seq = 0
        self.analysis = None
        self.running = True
        self._next_pub = 0.0
        self.cap = None
        self.compressed = False
        if isinstance(source, int) and source >= 0:
            self.cap = cv2.VideoCapture(source, cv2.CAP_V4L2)
            if not self.cap.isOpened():
                self.cap = cv2.VideoCapture(source)
            if not self.cap.isOpened():
                raise RuntimeError(f"Unable to open camera {source}")
            _configure_usb_camera(self.cap, *cam)
            if ctls:
                r = subprocess.run(["v4l2-ctl", "-d", f"/dev/video{source}", "-c", ctls],
                                   capture_output=True, text=True)
                if r.returncode:
                    self.get_logger().warning(f"v4l2-ctl failed: {r.stderr.strip()}")
            self.pub_info = self.create_publisher(CameraInfo, "/camera/camera_info", 10)
        else:
            topic = p("image_topic", "/camera/image_raw").value
            self.compressed = topic.endswith("/compressed")
            if self.compressed:
                self.create_subscription(CompressedImage, topic, self._on_compressed, qos_profile_sensor_data)
            else:
                self.create_subscription(Image, topic, self._on_image, qos_profile_sensor_data)
        self.infer_thread = threading.Thread(target=self._infer_loop, daemon=True)
        self.infer_thread.start()
        self.get_logger().info(f"vegetable detector up: backend={backend}, "
                               f"{'camera ' + str(source) if self.cap else 'topic input'}")

    # ------------------------------------------------------------------ input
    def _on_image(self, msg: Image) -> None:
        if msg.encoding not in ("rgb8", "bgr8"):
            self.get_logger().warning(f"unsupported encoding {msg.encoding}", throttle_duration_sec=5.0)
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step // 3, 3)[:, :msg.width]
        bgr = img[:, :, ::-1].copy() if msg.encoding == "rgb8" else img.copy()
        self._new_frame(bgr, msg.header.stamp)

    def _on_compressed(self, msg: CompressedImage) -> None:
        with self.lock:                  # newest only; decoded by the inference thread
            self.frame = (msg, msg.header.stamp)
            self.frame_seq += 1

    def _new_frame(self, bgr: np.ndarray, stamp) -> None:
        with self.lock:
            self.frame = (bgr, stamp)
            self.frame_seq += 1
            analysis = self.analysis
        now = time.monotonic()
        if not self.publish_image or now < self._next_pub:
            return
        # deadline schedule: frames arrive every 33 ms, "period since last" would round 15 fps down to 10
        self._next_pub = max(self._next_pub + self.stream_period, now - self.stream_period)
        annotated = annotate_frame(bgr, analysis, config=self.pipeline.config) if analysis else bgr
        msg = jpeg(annotated, stamp, self.frame_id, self.jpeg_quality)
        if msg:
            self.pub_img.publish(msg)

    def camera_step(self) -> bool:
        ok, frame = self.cap.read()
        if not ok:
            return False
        stamp = self.get_clock().now().to_msg()
        self._publish_camera_info(stamp, frame.shape[1], frame.shape[0])
        self._new_frame(frame, stamp)
        return True

    def _publish_camera_info(self, stamp, w: int, h: int) -> None:
        fx, fy, cx, cy, cw, ch = self.calib
        sx, sy = w / cw, h / ch
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = self.frame_id
        info.width, info.height = w, h
        info.distortion_model = "plumb_bob"
        info.d = [0.0] * 5
        info.k = [fx * sx, 0.0, cx * sx, 0.0, fy * sy, cy * sy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [fx * sx, 0.0, cx * sx, 0.0, 0.0, fy * sy, cy * sy, 0.0, 0.0, 0.0, 1.0, 0.0]
        self.pub_info.publish(info)

    # ------------------------------------------------------------------ inference
    def _infer_loop(self) -> None:
        done = 0
        next_run = 0.0
        while self.running:
            with self.lock:
                item, seq = self.frame, self.frame_seq
            if item is None or seq == done or time.monotonic() < next_run:
                time.sleep(0.005)
                continue
            done = seq
            if self.max_rate > 0:
                next_run = time.monotonic() + 1.0 / self.max_rate
            bgr, stamp = item
            if not isinstance(bgr, np.ndarray):           # CompressedImage from the topic
                bgr = cv2.imdecode(np.frombuffer(bytes(bgr.data), np.uint8), cv2.IMREAD_COLOR)
                if bgr is None:
                    continue
            analysis = self.pipeline.analyze_image(bgr, source="camera")
            if self.extra_latency > 0:
                time.sleep(self.extra_latency)
            if self.drop_prob > 0 or self.conf_noise > 0:
                analysis = self._degrade(analysis)
            with self.lock:
                self.analysis = analysis
            try:
                self._publish_results(analysis, bgr, stamp)
                if self.compressed and self.publish_image:    # annotated feed at the inference rate
                    out = jpeg(annotate_frame(bgr, analysis, config=self.pipeline.config), stamp, self.frame_id,
                               self.jpeg_quality)
                    if out:
                        self.pub_img.publish(out)
            except Exception:             # context torn down by Ctrl-C while this thread was mid-publish
                if self.running and rclpy.ok():
                    raise
                return

    def _degrade(self, analysis):
        """Simulation: drop detections at random and add noise to the confidence (RPi-like unreliability)."""
        import dataclasses
        items = []
        for it in analysis.items:
            if self.rng.random() < self.drop_prob:
                continue
            c = float(np.clip(it.detection.confidence + self.rng.normal(0.0, self.conf_noise), 0.0, 1.0))
            items.append(dataclasses.replace(it, detection=dataclasses.replace(it.detection, confidence=c)))
        return dataclasses.replace(analysis, items=items)

    def _publish_results(self, analysis, bgr: np.ndarray, stamp) -> None:
        arr = Detection2DArray()
        arr.header.stamp = stamp
        arr.header.frame_id = self.frame_id
        for item in analysis.items:
            x1, y1, x2, y2 = item.detection.bbox
            d = Detection2D()
            d.header = arr.header
            d.id = item.maturity.maturity_stage
            d.bbox.center.position.x = (x1 + x2) / 2.0
            d.bbox.center.position.y = (y1 + y2) / 2.0
            d.bbox.size_x = float(x2 - x1)
            d.bbox.size_y = float(y2 - y1)
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = item.maturity.vegetable
            hyp.hypothesis.score = float(item.detection.confidence)
            d.results.append(hyp)
            arr.detections.append(d)
        self.pub_det2d.publish(arr)
        frame = jpeg(bgr, stamp, self.frame_id, 90)
        if frame:
            self.pub_frame.publish(frame)
        payload = analysis.to_dict()
        payload["stamp"] = stamp.sec + stamp.nanosec * 1e-9
        self.pub_det.publish(String(data=json.dumps(payload)))
        if self.json_out:
            _write_json_atomic(Path(self.json_out), payload)


def main() -> None:
    rclpy.init()
    node = DetectorNode()
    try:
        if node.cap is not None:
            while rclpy.ok() and node.camera_step():
                rclpy.spin_once(node, timeout_sec=0.0)
        else:
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:          # rclpy can fail taking a message while Ctrl-C tears the context down
        if rclpy.ok():
            raise
    finally:
        node.running = False
        node.infer_thread.join(timeout=5.0)
        if node.cap is not None:
            node.cap.release()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
