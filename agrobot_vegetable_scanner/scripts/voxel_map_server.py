#!/usr/bin/env python3
"""Serve a saved voxel map to Nav2, MoveIt and Foxglove.

  /voxel_obstacles    nav_msgs/OccupancyGrid (transient local): the occupied voxels in the robot's height band,
                      100 = obstacle, -1 elsewhere (so a StaticLayer with use_maximum adds only obstacles to a costmap);
                      on the exact geometry of /map (parameter align_topic) so it never makes the costmap resize
  /voxel_map/cloud    sensor_msgs/PointCloud2 (transient local): the occupied voxel centres (Foxglove 3D panel)
  MoveIt              the voxels within `arm_reach` of the robot are merged into boxes and sent as the collision object
                      "voxel_map" through /apply_planning_scene; refreshed when the robot moved > `refresh_dist` or turned > `refresh_yaw`.
Parameters: map (voxels.npz or its directory), z_lo / z_hi (band, m), grid_res, arm_reach, ground_z (voxels below are
soil and are not sent to MoveIt), max_boxes, moveit (bool), frame (map), robot_frame (base_footprint).
"""
import math
import os

import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from agrobot_vegetable_scanner.voxel.consumers import height_band_grid, merge_boxes

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class VoxelMapServer(Node):
    def __init__(self) -> None:
        super().__init__("voxel_map_server")
        dyn = ParameterDescriptor(dynamic_typing=True)
        p = self.declare_parameter
        path = os.path.expanduser(p("map", "").value)
        if os.path.isdir(path):
            path = os.path.join(path, "voxels.npz")
        if not os.path.isfile(path):
            raise RuntimeError(f"voxel map not found: '{path}' (parameter 'map')")
        z = np.load(path)
        self.occ = z["occ"].astype(np.int64)
        self.res = float(z["res"])
        self.origin = np.asarray(z["origin"], np.float64)
        self.pts = self.origin + (self.occ + 0.5) * self.res
        # per-voxel camera colour (build_voxel_map.py); older maps have none: colour by height instead
        if "rgb" in z.files:
            self.rgb = z["rgb"].astype(np.uint32)
        else:
            t = np.clip((self.pts[:, 2] - self.pts[:, 2].min()) / max(np.ptp(self.pts[:, 2]), 1e-3), 0, 1) if len(self.pts) else np.zeros(0)
            self.rgb = np.stack([255 * t, 255 * (1 - abs(2 * t - 1)), 255 * (1 - t)], axis=1).astype(np.uint32)
        self.frame = p("frame", "map").value
        self.robot_frame = p("robot_frame", "base_footprint").value
        # band of the 2D obstacle grid = the BASE's height (chassis top ~0.13 m, lidar ~0.18 m): canopy overhanging the
        # lane above it must not block the lane (the arm's clearance is MoveIt's job, from the same voxel map)
        self.z_lo, self.z_hi = float(p("z_lo", 0.06, dyn).value), float(p("z_hi", 0.22, dyn).value)
        self.grid_res = float(p("grid_res", 0.05, dyn).value)
        self.reach = float(p("arm_reach", 0.6, dyn).value)
        self.ground_z = float(p("ground_z", 0.05, dyn).value)
        self.max_boxes = int(p("max_boxes", 400).value)
        # MoveIt converts a collision object into its own planning frame when it is added, so the boxes are re-sent
        # whenever the robot has moved or turned noticeably (the arm reaches ~0.3 m: 5 cm / 3 deg keeps them in place)
        self.refresh_dist = float(p("refresh_dist", 0.05, dyn).value)
        self.refresh_yaw = float(p("refresh_yaw", 0.05, dyn).value)
        self.use_moveit = bool(p("moveit", True).value)
        self.align_topic = p("align_topic", "/map").value
        self.pub_grid = self.create_publisher(OccupancyGrid, "/voxel_obstacles", LATCHED)
        self.pub_cloud = self.create_publisher(PointCloud2, "/voxel_map/cloud", LATCHED)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.cli = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.last_xy = None
        self.last_yaw = 0.0
        self.n_sent = 0
        self.map_msg = None
        self.published = False
        if self.align_topic:
            self.create_subscription(OccupancyGrid, self.align_topic, self._on_map, LATCHED)
        self.create_timer(0.5, self._static_when_ready)
        self.t_start = self.get_clock().now()
        if self.use_moveit:
            self.create_timer(1.0, self._update_moveit)
        self.get_logger().info(f"voxel map {path}: {len(self.pts)} occupied voxels of {self.res * 100:.0f} cm")

    def _on_map(self, m: OccupancyGrid) -> None:
        self.map_msg = m

    def _static_when_ready(self) -> None:
        """Publish /voxel_obstacles once, on the exact geometry of the static /map (so a costmap StaticLayer never
        resizes the shared costmap), or on the voxels' own bounds if no /map shows up within 20 s."""
        if self.published:
            return
        waited = (self.get_clock().now() - self.t_start).nanoseconds * 1e-9
        if self.align_topic and self.map_msg is None and waited < 20.0:
            return
        self.published = True
        self._publish_static()

    def _publish_static(self) -> None:
        mm = self.map_msg
        if mm is not None:
            ox, oy, res = mm.info.origin.position.x, mm.info.origin.position.y, mm.info.resolution
            g = height_band_grid(self.occ, self.origin, self.res, self.z_lo, self.z_hi, res, unknown=True,
                                 extent=(ox, oy, ox + mm.info.width * res, oy + mm.info.height * res),
                                 size_cells=(mm.info.width, mm.info.height))
        else:
            self.get_logger().warning("no /map to align to: /voxel_obstacles uses the voxel map's own bounds "
                                      "(fine for a local costmap, not for a global StaticLayer)")
            g = height_band_grid(self.occ, self.origin, self.res, self.z_lo, self.z_hi, self.grid_res, unknown=True)
        m = OccupancyGrid()
        m.header = Header(frame_id=self.frame)
        m.info.resolution, m.info.width, m.info.height = g.resolution, g.width, g.height
        m.info.origin.position.x, m.info.origin.position.y = g.origin_x, g.origin_y
        m.info.origin.orientation.w = 1.0
        m.data = g.data.tolist()
        self.pub_grid.publish(m)
        c = PointCloud2(header=Header(frame_id=self.frame), height=1, width=len(self.pts), is_dense=True)
        c.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate("xyz")]
        c.fields.append(PointField(name="rgb", offset=12, datatype=PointField.FLOAT32, count=1))   # packed 0x00RRGGBB
        c.point_step, c.row_step = 16, 16 * len(self.pts)
        buf = np.zeros(len(self.pts), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<u4")])
        buf["x"], buf["y"], buf["z"] = self.pts[:, 0], self.pts[:, 1], self.pts[:, 2]
        buf["rgb"] = (self.rgb[:, 0] << 16) | (self.rgb[:, 1] << 8) | self.rgb[:, 2]
        c.data = buf.tobytes()
        self.pub_cloud.publish(c)
        self.get_logger().info(f"/voxel_obstacles {g.width}x{g.height} cells, {int((g.data == 100).sum())} obstacle cells "
                               f"in z {self.z_lo}..{self.z_hi} m")

    def _update_moveit(self) -> None:
        try:
            tr = self.tf.lookup_transform(self.frame, self.robot_frame, rclpy.time.Time()).transform
        except TransformException:
            return
        t, q = tr.translation, tr.rotation
        xy = (t.x, t.y)
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.last_xy is not None and math.dist(xy, self.last_xy) < self.refresh_dist and \
                abs(math.remainder(yaw - self.last_yaw, 2 * math.pi)) < self.refresh_yaw:
            return
        if not self.cli.service_is_ready():
            return
        self.last_xy, self.last_yaw = xy, yaw
        d = np.hypot(self.pts[:, 0] - xy[0], self.pts[:, 1] - xy[1])
        sel = (d <= self.reach) & (self.pts[:, 2] > self.ground_z)
        boxes = merge_boxes(self.occ[sel])
        boxes.sort(key=lambda b: np.hypot((b[0] + b[3]) / 2 * self.res + self.origin[0] - xy[0],
                                          (b[1] + b[4]) / 2 * self.res + self.origin[1] - xy[1]))
        boxes = boxes[:self.max_boxes]
        remove = CollisionObject(id="voxel_map", operation=CollisionObject.REMOVE)
        remove.header.frame_id = self.frame
        add = CollisionObject(id="voxel_map", operation=CollisionObject.ADD)
        add.header.frame_id = self.frame
        for i0, j0, k0, i1, j1, k1 in boxes:
            sp = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[(i1 - i0) * self.res, (j1 - j0) * self.res,
                                                                     (k1 - k0) * self.res])
            pose = Pose()
            pose.position.x = self.origin[0] + (i0 + i1) / 2 * self.res
            pose.position.y = self.origin[1] + (j0 + j1) / 2 * self.res
            pose.position.z = self.origin[2] + (k0 + k1) / 2 * self.res
            pose.orientation.w = 1.0
            add.primitives.append(sp)
            add.primitive_poses.append(pose)
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = [remove] + ([add] if boxes else [])
        self.cli.call_async(ApplyPlanningScene.Request(scene=scene))
        self.n_sent += 1
        self.get_logger().info(f"planning scene: {len(boxes)} boxes within {self.reach} m of ({xy[0]:.2f}, {xy[1]:.2f})")


def main() -> None:
    rclpy.init()
    node = VoxelMapServer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():                 # after Ctrl-C the context is already shut down: destroying the node would raise
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
