#!/usr/bin/env python3
"""
frontier_explorer.py

Autonomous Frontier Exploration node for ROS 2 Jazzy + Nav2:
  1. Subscribes to /map (OccupancyGrid) and looks up map -> base_footprint TF.
  2. Finds frontier clusters (free cells bordering unknown space) with clearance
     from lethal obstacles.
  3. Sends NavigateToPose goals to Nav2 and blacklists unreachable frontiers.
  4. Once no reachable frontiers remain, calls /save_map_now and exits with 0.
"""

from collections import deque
import math
import sys

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener


class FrontierExplorer(Node):
    def __init__(self):
        super().__init__('frontier_explorer')

        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('min_frontier_size', 8)        # cells
        self.declare_parameter('obstacle_clearance_m', 0.10)  # meters away from walls
        self.declare_parameter('goal_timeout_s', 45.0)
        self.declare_parameter('blacklist_radius_m', 0.20)
        self.declare_parameter('max_empty_checks', 3)         # consecutive checks before done

        self.map_frame = self.get_parameter('map_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.min_cluster = int(self.get_parameter('min_frontier_size').value)
        self.clearance_m = float(self.get_parameter('obstacle_clearance_m').value)
        self.goal_timeout = float(self.get_parameter('goal_timeout_s').value)
        self.blacklist_radius = float(self.get_parameter('blacklist_radius_m').value)
        self.max_empty_checks = int(self.get_parameter('max_empty_checks').value)

        # Robot pose in the map frame: slam_toolbox's /pose (<1 Hz, tiny) is used while it is fresh. The TF listener
        # (a Python subscriber to ~120 /tf messages per second: ~80% of an RPi core) is created only if /pose is
        # missing (e.g. no slam_toolbox), so the old behaviour stays as a fallback.
        self.tf_buffer = None
        self.tf_listener = None
        self.slam_pose = None            # (x, y, time in s)
        self.pose_sub = self.create_subscription(PoseWithCovarianceStamped, '/pose', self.pose_cb, 10)

        self.map_msg: OccupancyGrid = None
        self.blacklist = []  # list of (x, y) failed goals
        self.nav_in_progress = False
        self.goal_seq = 0            # id of the goal in flight; answers for an older (timed-out) goal are ignored
        self.current_goal_xy = None
        self.goal_handle = None
        self.goal_sent_time_ns = 0
        self.empty_frontier_count = 0
        self.finished = False

        self.map_sub = self.create_subscription(
            OccupancyGrid, '/map', self.map_cb, 10
        )
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.save_client = self.create_client(Empty, '/save_map_now')

        self.timer = self.create_timer(2.0, self.explore_tick)
        self.get_logger().info('Frontier Explorer started. Waiting for /map and Nav2...')

    def map_cb(self, msg: OccupancyGrid):
        self.map_msg = msg

    def pose_cb(self, msg: PoseWithCovarianceStamped):
        p = msg.pose.pose.position
        self.slam_pose = (p.x, p.y, self.get_clock().now().nanoseconds / 1e9)

    def get_robot_xy(self):
        if self.slam_pose is not None:
            x, y, t = self.slam_pose
            if self.get_clock().now().nanoseconds / 1e9 - t < 30.0:   # /pose only updates while the robot moves
                return x, y
        if self.tf_buffer is None:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
        try:
            t = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, rclpy.time.Time()
            )
            return t.transform.translation.x, t.transform.translation.y
        except Exception:
            return None

    def is_blacklisted(self, wx: float, wy: float) -> bool:
        for bx, by in self.blacklist:
            if math.hypot(wx - bx, wy - by) < self.blacklist_radius:
                return True
        return False

    def find_frontiers(self, msg: OccupancyGrid):
        """Return list of (centroid_x, centroid_y, cluster_size) in world coordinates.

        Same result as the original per-cell Python loops (free cell touching unknown space, with obstacle
        clearance, 8-connected clusters, median cell as goal) but computed with numpy on the whole grid: the
        loops took ~85% of a core on the RPi every 2 s and starved the rest of the autonomy stack."""
        w = msg.info.width
        h = msg.info.height
        if w < 3 or h < 3 or len(msg.data) != w * h:
            return []                                  # empty / inconsistent map message
        res = msg.info.resolution
        ox = msg.info.origin.position.x
        oy = msg.info.origin.position.y
        grid = np.asarray(msg.data, dtype=np.int16).reshape(h, w)
        clearance_cells = max(1, int(self.clearance_m / res))

        free = grid == 0
        unknown = grid == -1
        occupied = grid > 50

        # touches_unknown: any of the 4 neighbours is unknown (outside the map counts as not unknown)
        touch = np.zeros((h, w), dtype=bool)
        touch[1:, :] |= unknown[:-1, :]
        touch[:-1, :] |= unknown[1:, :]
        touch[:, 1:] |= unknown[:, :-1]
        touch[:, :-1] |= unknown[:, 1:]

        # is_safe_free: no occupied cell inside the (2c+1)^2 box (outside the map counts as free)
        near_occ = np.zeros((h, w), dtype=bool)
        c = clearance_cells
        for dy in range(-c, c + 1):
            for dx in range(-c, c + 1):
                ys0, ys1 = max(0, -dy), min(h, h - dy)
                xs0, xs1 = max(0, -dx), min(w, w - dx)
                near_occ[ys0:ys1, xs0:xs1] |= occupied[ys0 + dy:ys1 + dy, xs0 + dx:xs1 + dx]

        cand = free & touch & ~near_occ
        cand[0, :] = cand[-1, :] = False          # the original only visits cells 1 <= x < w-1, 1 <= y < h-1
        cand[:, 0] = cand[:, -1] = False
        ys, xs = np.nonzero(cand)
        todo = set(zip(xs.tolist(), ys.tolist()))

        clusters = []
        while todo:
            seed = todo.pop()
            q = deque([seed])
            cluster = [seed]
            while q:
                cx, cy = q.popleft()
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        n = (cx + dx, cy + dy)
                        if n in todo:
                            todo.remove(n)
                            q.append(n)
                            cluster.append(n)
            if len(cluster) >= self.min_cluster:
                # Pick the median cell in the cluster so the goal stays on valid free space
                cluster.sort()
                mx, my = cluster[len(cluster) // 2]
                wx = ox + (mx + 0.5) * res
                wy = oy + (my + 0.5) * res
                if not self.is_blacklisted(wx, wy):
                    clusters.append((wx, wy, len(cluster)))
        return clusters

    def explore_tick(self):
        if self.finished or self.map_msg is None:
            return

        if not self.nav_client.server_is_ready():
            self.get_logger().info(
                'Waiting for NavigateToPose action server...', throttle_duration_sec=5.0
            )
            return

        robot_xy = self.get_robot_xy()
        if robot_xy is None:
            self.get_logger().info(
                f'Waiting for TF {self.map_frame} -> {self.base_frame}...',
                throttle_duration_sec=5.0,
            )
            return

        # Monitor active goal timeout
        if self.nav_in_progress:
            elapsed = (self.get_clock().now().nanoseconds - self.goal_sent_time_ns) / 1e9
            if elapsed > self.goal_timeout:
                self.get_logger().warn('Frontier goal timed out; blacklisting and replanning.')
                if self.current_goal_xy:
                    self.blacklist.append(self.current_goal_xy)
                if self.goal_handle is not None:
                    self.goal_handle.cancel_goal_async()
                self.goal_seq += 1
                self.nav_in_progress = False
            return

        frontiers = self.find_frontiers(self.map_msg)
        if not frontiers:
            self.empty_frontier_count += 1
            self.get_logger().info(
                f'No reachable frontiers found ({self.empty_frontier_count}/{self.max_empty_checks})'
            )
            if self.empty_frontier_count >= self.max_empty_checks:
                self.finish_exploration()
            return

        self.empty_frontier_count = 0

        # Score frontiers: prefer closer frontiers with a bonus for larger size
        rx, ry = robot_xy
        frontiers.sort(key=lambda f: math.hypot(f[0] - rx, f[1] - ry) - 0.05 * f[2])
        target_x, target_y, size = frontiers[0]
        self.send_goal(target_x, target_y, rx, ry, size)

    def send_goal(self, gx: float, gy: float, rx: float, ry: float, size: int):
        yaw = math.atan2(gy - ry, gx - rx)
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = gx
        goal.pose.pose.position.y = gy
        goal.pose.pose.orientation.z = math.sin(yaw * 0.5)
        goal.pose.pose.orientation.w = math.cos(yaw * 0.5)

        self.current_goal_xy = (gx, gy)
        self.goal_handle = None
        self.goal_seq += 1
        seq = self.goal_seq
        self.nav_in_progress = True
        self.goal_sent_time_ns = self.get_clock().now().nanoseconds

        self.get_logger().info(
            f'Exploring frontier at ({gx:.2f}, {gy:.2f}) [size={size} cells, '
            f'remaining clusters={len(self.blacklist)} blacklisted]'
        )
        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(lambda f: self.goal_response_cb(f, seq))

    def goal_response_cb(self, future, seq):
        goal_handle = future.result()
        if seq != self.goal_seq:          # the goal timed out before Nav2 answered: do not let it drive on
            if goal_handle.accepted:
                goal_handle.cancel_goal_async()
            return
        if not goal_handle.accepted:
            self.get_logger().warn('Goal rejected by Nav2; blacklisting frontier.')
            if self.current_goal_xy:
                self.blacklist.append(self.current_goal_xy)
            self.nav_in_progress = False
            return

        self.goal_handle = goal_handle
        res_future = goal_handle.get_result_async()
        res_future.add_done_callback(lambda f: self.goal_result_cb(f, seq))

    def goal_result_cb(self, future, seq):
        if seq != self.goal_seq:          # result of a cancelled goal: it must not blacklist the current one
            return
        status = future.result().status
        # STATUS_SUCCEEDED == 4
        if status != 4 and self.current_goal_xy:
            self.get_logger().warn(
                f'Goal ended with status {status}; blacklisting ({self.current_goal_xy[0]:.2f}, '
                f'{self.current_goal_xy[1]:.2f})'
            )
            self.blacklist.append(self.current_goal_xy)
        else:
            self.get_logger().info('Reached frontier!')
        self.nav_in_progress = False

    def finish_exploration(self):
        self.get_logger().info('=== Exploration complete! Saving map via /save_map_now ===')
        self.timer.cancel()
        # no nested spin inside a timer callback: finish when the save answers (or after 10 s)
        if self.save_client.service_is_ready():
            self.save_client.call_async(Empty.Request()).add_done_callback(lambda _: setattr(self, 'finished', True))
            self.create_timer(10.0, lambda: setattr(self, 'finished', True))
        else:
            self.finished = True


def main(args=None):
    rclpy.init(args=args)
    node = FrontierExplorer()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(0)


if __name__ == '__main__':
    main()
