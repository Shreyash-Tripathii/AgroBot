#!/usr/bin/env python3
"""Crop registry: monocular localisation of detections in the 3D voxel map + SQLite de-duplication + Foxglove markers.

For every detection (conf >= min_conf): rays through the box (camera_info intrinsics) -> map frame with TF at the
image time -> first surface of the voxel map (voxel_map: dir or voxels.npz from build_voxel_map.py; median of 5 rays
+ fruit_radius) within d_max -> CropRegistry.observe(). Legacy: without voxel_map, the nearest crop-row plane
(row_planes YAML). A snapshot
crop of the frame is saved whenever a record gets a better label.

  in   /vegetable_maturity/detections_2d, /camera/camera_info, /vegetable_maturity/frame/compressed, /scanner/state,
       /scanner/pixel_error, TF (map <- camera_optical_frame)
  out  /registry/markers (MarkerArray), /registry/stats (String JSON); database <data_dir>/crop_registry.db,
       snapshots <data_dir>/images/
"""
from __future__ import annotations

import json
import math
import os
import threading
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
import yaml
from builtin_interfaces.msg import Duration as DurationMsg
from geometry_msgs.msg import Point, PointStamped, Vector3Stamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage
from std_msgs.msg import ColorRGBA, String
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray
from visualization_msgs.msg import Marker, MarkerArray

from agrobot_vegetable_scanner.geometry import make_locator, pixel_ray, quat_to_matrix
from agrobot_vegetable_scanner.registry_db import CropRegistry

MATURITY_RGB = {"unripe": (0.15, 0.75, 0.2), "turning": (1.0, 0.85, 0.1), "ripe": (0.9, 0.1, 0.1),
                "overripe": (0.45, 0.25, 0.1)}


def rgba(rgb, a=1.0) -> ColorRGBA:
    return ColorRGBA(r=float(rgb[0]), g=float(rgb[1]), b=float(rgb[2]), a=float(a))


class RegistryNode(Node):
    def __init__(self) -> None:
        super().__init__("crop_registry")
        dyn = ParameterDescriptor(dynamic_typing=True)
        p = self.declare_parameter
        self.map_frame = p("map_frame", "map").value
        self.odom_frame = p("odom_frame", "odom").value
        self.min_conf = float(p("min_conf", 0.30, dyn).value)
        self.d_max = float(p("d_max", 2.0, dyn).value)
        from agrobot_navigation.paths import data_dir as ws_data
        data_dir = Path(os.path.expanduser(p("data_dir", "").value or ws_data("crop_registry")))
        planes_file = p("row_planes", "").value
        self.locator = make_locator(p("voxel_map", "").value, planes_file, self.d_max,
                                    float(p("fruit_radius", 0.035).value), float(p("ground_z", 0.03).value),
                                    self.get_logger().info, float(p("fruit_size", 0.07).value),
                                    bool(p("size_fallback", True).value))
        self.registry = CropRegistry(str(data_dir / "crop_registry.db"), radius=float(p("merge_radius", 0.12, dyn).value),
                                     confirm_count=int(p("confirm_count", 3).value))
        self.img_dir = data_dir / "images"
        self.img_dir.mkdir(parents=True, exist_ok=True)
        cfg = (yaml.safe_load(open(planes_file)) or {}) if planes_file and self.locator.voxels is None else {}
        self.planes = self.locator.planes                # drawn in Foxglove only in the legacy plane mode
        self.plane_height = float(cfg.get("visual_height", 0.6))
        if not self.locator.ready:
            self.get_logger().error("no voxel map and no row planes: nothing can be localised")

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.cam = None
        self.frames: deque = deque(maxlen=30)      # (stamp ns, CompressedImage)
        self.scanner_state = "?"
        self.pixel_error = 0.0
        self.last_ray = None                         # (origin, hit point or end point, hit?)
        self.stats = {"processed": 0, "localised": 0, "no_hit": 0, "tf_fail": 0}
        self.lock = threading.Lock()

        # detections wait `latency_s` before they are localised, so TF (odometry) has caught up with the image time
        self.latency = float(p("latency_s", 0.25, dyn).value)
        self.pending: deque = deque(maxlen=200)
        self.create_subscription(Detection2DArray, "/vegetable_maturity/detections_2d",
                                 lambda m: self.pending.append(m) if m.detections else None, 20)
        self.create_timer(0.05, self._process_pending)
        self.create_subscription(CameraInfo, "/camera/camera_info", self._on_info, qos_profile_sensor_data)
        self.create_subscription(CompressedImage, "/vegetable_maturity/frame/compressed",
                                 lambda m: self.frames.append((Time.from_msg(m.header.stamp).nanoseconds, m)), 5)
        self.create_subscription(String, "/scanner/state", self._on_state, 10)
        # the scanner's verdict per vegetable: unresolved (occluded after peeks / advances) -> needs review
        self.create_subscription(PointStamped, "/scanner/unresolved", self._on_unresolved, 10)
        self.create_subscription(PointStamped, "/scanner/verified", self._on_verified, 10)
        self.create_subscription(Vector3Stamped, "/scanner/pixel_error",
                                 lambda m: setattr(self, "pixel_error", m.vector.z), 10)
        self.pub_markers = self.create_publisher(MarkerArray, "/registry/markers", 2)
        self.pub_stats = self.create_publisher(String, "/registry/stats", 2)
        self.create_timer(0.5, self._publish)
        self.get_logger().info(f"crop registry: {data_dir / 'crop_registry.db'}")

    def _on_info(self, m: CameraInfo) -> None:
        self.cam = (m.k[0], m.k[4], m.k[2], m.k[5])

    def _on_unresolved(self, m: PointStamped) -> None:
        rec = self.registry.flag_for_review(m.point.x, m.point.y, m.point.z, self.get_clock().now().nanoseconds * 1e-9)
        self.get_logger().info(f"#{rec.id} flagged for review: the scanner could not verify it (occluded?)")

    def _on_verified(self, m: PointStamped) -> None:
        hit = self.registry.nearest(m.point.x, m.point.y, m.point.z)
        if hit is not None and hit[0].needs_review:
            self.registry.set_reviewed(hit[0].id, False)

    def _on_state(self, m: String) -> None:
        self.scanner_state = m.data

    # ------------------------------------------------------------------ localisation
    def _process_pending(self) -> None:
        now = self.get_clock().now()
        while self.pending and (now - Time.from_msg(self.pending[0].header.stamp)).nanoseconds * 1e-9 >= self.latency:
            self._on_dets(self.pending.popleft())

    def _on_dets(self, m: Detection2DArray) -> None:
        if self.cam is None or not m.detections:
            return
        stamp = Time.from_msg(m.header.stamp)
        # camera in odom at the exact image time (fast, smooth), map <- odom as latest available: the localiser
        # publishes map -> odom less often than the camera runs, and it changes slowly
        try:
            t_oc = self.tf.lookup_transform(self.odom_frame, m.header.frame_id, stamp)
            t_mo = self.tf.lookup_transform(self.map_frame, self.odom_frame, Time())
        except TransformException as e:
            self.stats["tf_fail"] += 1
            self.get_logger().warning(f"no TF {self.map_frame} <- {self.odom_frame} <- {m.header.frame_id}: {e}",
                                      throttle_duration_sec=5.0)
            return
        r_mo, p_mo = self._rt(t_mo)
        r_oc, p_oc = self._rt(t_oc)
        rot = r_mo @ r_oc
        origin = r_mo @ p_oc + p_mo
        for d in m.detections:
            if not d.results:
                continue
            conf = d.results[0].hypothesis.score
            if conf < self.min_conf:
                continue
            self.stats["processed"] += 1
            u, v = d.bbox.center.position.x, d.bbox.center.position.y
            hit = self.locator.locate(origin, rot, self.cam, u, v, d.bbox.size_x, d.bbox.size_y)
            if hit is None:
                self.stats["no_hit"] += 1
                self.last_ray = (origin, origin + rot @ pixel_ray(u, v, *self.cam) * self.d_max, False)
                continue
            point = hit[0]
            self.last_ray = (origin, point, True)
            self.stats["localised"] += 1
            if hit[1] != "voxel map":
                self.stats["size_only"] = self.stats.get("size_only", 0) + 1
            rec, is_new, better = self.registry.observe(
                d.results[0].hypothesis.class_id or "vegetable", d.id or "unknown", conf,
                float(point[0]), float(point[1]), float(point[2]), stamp.nanoseconds * 1e-9)
            if better:
                self._save_snapshot(rec.id, stamp.nanoseconds, d)
            if is_new:
                self.get_logger().info(f"new candidate #{rec.id} {rec.veg_type}/{rec.maturity} at "
                                       f"({point[0]:.2f}, {point[1]:.2f}, {point[2]:.2f}) on the {hit[1]}")
            elif rec.confirmed and rec.obs_count == self.registry.confirm_count:
                self.get_logger().info(f"confirmed #{rec.id} after {rec.obs_count} observations")

    @staticmethod
    def _rt(tf):
        tr, q = tf.transform.translation, tf.transform.rotation
        return quat_to_matrix(q.x, q.y, q.z, q.w), np.array([tr.x, tr.y, tr.z])

    def _save_snapshot(self, rec_id: int, stamp_ns: int, d) -> None:
        if not self.frames:
            return
        ts, frame = min(self.frames, key=lambda f: abs(f[0] - stamp_ns))
        if abs(ts - stamp_ns) > 0.2e9:
            return
        img = cv2.imdecode(np.frombuffer(frame.data, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return
        h, w = img.shape[:2]
        pad = 0.25
        cx, cy, bw, bh = d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.size_x, d.bbox.size_y
        x1, x2 = int(max(0, cx - bw * (0.5 + pad))), int(min(w, cx + bw * (0.5 + pad)))
        y1, y2 = int(max(0, cy - bh * (0.5 + pad))), int(min(h, cy + bh * (0.5 + pad)))
        if x2 <= x1 or y2 <= y1:
            return
        path = self.img_dir / f"veg_{rec_id:04d}.jpg"
        cv2.imwrite(str(path), img[y1:y2, x1:x2])
        self.registry.set_image(rec_id, str(path))

    # ------------------------------------------------------------------ outputs
    def _publish(self) -> None:
        for small, big in self.registry.absorb_satellites(self.get_clock().now().nanoseconds * 1e-9):
            self.get_logger().info(f"merged partial-view cluster #{small} into #{big}")
        records = self.registry.all()
        now = self.get_clock().now().to_msg()
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)

        def marker(ns, mid, mtype):
            mk = Marker()
            mk.header.frame_id, mk.header.stamp, mk.ns, mk.id, mk.type = self.map_frame, now, ns, mid, mtype
            mk.action = Marker.ADD
            mk.pose.orientation.w = 1.0
            mk.lifetime = DurationMsg(sec=2)
            return mk

        for r in records:
            s = marker("vegetables", r.id, Marker.SPHERE)
            s.pose.position = Point(x=r.map_x, y=r.map_y, z=r.map_z)
            s.scale.x = s.scale.y = s.scale.z = 0.08
            s.color = rgba(MATURITY_RGB.get(r.maturity, (0.6, 0.6, 0.6))) if r.confirmed else rgba((0.6, 0.6, 0.6), 0.4)
            if r.needs_review:                        # could not be verified: orange, with a "?" label
                s.color = rgba((1.0, 0.55, 0.0), 0.9)
            arr.markers.append(s)
            if r.confirmed or r.needs_review:
                t = marker("labels", r.id, Marker.TEXT_VIEW_FACING)
                t.pose.position = Point(x=r.map_x, y=r.map_y, z=r.map_z + 0.1)
                t.scale.z = 0.045
                t.color = rgba((1, 1, 1))
                t.text = f"{r.id} | {r.veg_type} | {r.maturity} | {r.confidence * 100:.0f}%" + (
                    " | ? review" if r.needs_review else "")
                arr.markers.append(t)
        for i, pl in enumerate(self.planes):
            c = marker("row_planes", i, Marker.CUBE)
            along = np.cross(pl.normal, [0.0, 0.0, 1.0])
            xr = pl.x_range or (pl.p0[0] - 3, pl.p0[0] + 3)
            zr = pl.z_range or (0.0, self.plane_height)
            length = (xr[1] - xr[0]) if abs(along[0]) > 0.7 else 6.0
            c.pose.position = Point(x=(xr[0] + xr[1]) / 2 if abs(along[0]) > 0.7 else float(pl.p0[0]),
                                    y=float(pl.p0[1]), z=(zr[0] + zr[1]) / 2)
            yaw = math.atan2(along[1], along[0])
            c.pose.orientation.z, c.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            c.scale.x, c.scale.y, c.scale.z = length, 0.005, zr[1] - zr[0]
            c.color = rgba((0.2, 0.6, 1.0), 0.15)
            arr.markers.append(c)
        if self.last_ray is not None:
            o, e, hit = self.last_ray
            a = marker("ray", 0, Marker.ARROW)
            a.points = [Point(x=float(o[0]), y=float(o[1]), z=float(o[2])), Point(x=float(e[0]), y=float(e[1]), z=float(e[2]))]
            a.scale.x, a.scale.y, a.scale.z = 0.008, 0.02, 0.03
            a.color = rgba((1.0, 0.9, 0.0) if hit else (1.0, 0.3, 0.3), 0.9)
            arr.markers.append(a)
        self.pub_markers.publish(arr)
        confirmed = [r for r in records if r.confirmed]
        stats = dict(self.stats, confirmed=len(confirmed), candidates=len(records) - len(confirmed),
                     raw_observations=self.registry.raw_observations, scanner_state=self.scanner_state,
                     pixel_error=round(self.pixel_error, 1), needs_review=sum(r.needs_review for r in records),
                     by_maturity={m: sum(r.maturity == m for r in confirmed) for m in MATURITY_RGB})
        self.pub_stats.publish(String(data=json.dumps(stats)))

    def destroy_node(self) -> None:
        self.registry.close()
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node = RegistryNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:          # rclpy can fail taking a message while Ctrl-C tears the context down
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
