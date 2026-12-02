#!/usr/bin/env python3
"""Kinematic stand-in for Gazebo, used ONLY to test the experiment harness (never for results).

Publishes /clock, odom -> base_footprint, base_footprint -> lidar_link, /odometry/filtered, a ray-cast /scan of the
variant's blocks (plus the moving cylinder) and /fake/gt; integrates /cmd_vel as a unicycle. Teleports: /fake/set_pose.
"""
import argparse
import math
import os
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
from lib import geom, worlds          # noqa: E402

DT = 0.02


class FakeWorld(Node):
    def __init__(self, variant, pose):
        super().__init__('fake_world')
        self.blocks = geom.blocks_of(variant)
        self.gt = list(pose)
        self.odom = [0.0, 0.0, 0.0]
        self.cmd, self.cmd_t = (0.0, 0.0), -1.0
        self.v = self.w = 0.0
        self.t, self.k = 1.0, 0                     # like a freshly started Gazebo
        self.obst, self.obst_v = [20.0, 20.0], [0.0, 0.0]
        self.rng = np.random.default_rng(0)
        self.clock = self.create_publisher(Clock, '/clock', 10)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.odom_pub = self.create_publisher(Odometry, '/odometry/filtered', 10)
        self.gt_pub = self.create_publisher(PoseStamped, '/fake/gt', 50)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(PoseStamped, '/fake/set_pose', self.on_pose, 10)
        self.create_subscription(Twist, '/fake/obstacle_vel', lambda m: self.obst_v.__setitem__(slice(None), [m.linear.x, m.linear.y]), 10)
        self.tfb = TransformBroadcaster(self)
        self.stfb = StaticTransformBroadcaster(self)
        st = TransformStamped()
        st.header.frame_id, st.child_frame_id = 'base_footprint', 'lidar_link'
        st.transform.translation.x, st.transform.translation.z = geom.LIDAR_IN_BASE[0], 0.15
        st.transform.rotation.w = 1.0
        self.stfb.sendTransform(st)
        self.create_timer(DT, self.step)

    def on_cmd(self, m):
        self.cmd, self.cmd_t = (m.linear.x, m.angular.z), self.t

    def on_pose(self, m):
        q = m.pose.orientation
        yaw = 2 * math.atan2(q.z, q.w)
        if m.header.frame_id == 'obstacle':
            self.obst = [m.pose.position.x, m.pose.position.y]
        else:
            self.gt = [m.pose.position.x, m.pose.position.y, yaw]

    def stamp(self):
        c = Clock().clock
        c.sec, c.nanosec = int(self.t), int((self.t % 1.0) * 1e9)
        return c

    def step(self):
        self.t += DT
        self.k += 1
        v, w = self.cmd if self.t - self.cmd_t < 0.5 else (0.0, 0.0)
        self.v += max(-2.5 * DT, min(2.5 * DT, v - self.v))
        self.w += max(-3.2 * DT, min(3.2 * DT, w - self.w))
        for p in (self.gt, self.odom):
            th = p[2] + 0.5 * self.w * DT
            p[0] += self.v * math.cos(th) * DT
            p[1] += self.v * math.sin(th) * DT
            p[2] = math.atan2(math.sin(p[2] + self.w * DT), math.cos(p[2] + self.w * DT))
        self.obst[0] += self.obst_v[0] * DT
        self.obst[1] += self.obst_v[1] * DT
        now = self.stamp()
        c = Clock()
        c.clock = now
        self.clock.publish(c)
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = now, 'odom', 'base_footprint'
        tf.transform.translation.x, tf.transform.translation.y = self.odom[0], self.odom[1]
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(self.odom[2] / 2), math.cos(self.odom[2] / 2)
        self.tfb.sendTransform(tf)
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = now, 'odom', 'base_footprint'
        o.pose.pose.position.x, o.pose.pose.position.y = self.odom[0], self.odom[1]
        o.pose.pose.orientation = tf.transform.rotation
        o.twist.twist.linear.x, o.twist.twist.angular.z = self.v, self.w
        self.odom_pub.publish(o)
        for name, x, y, th in (('agrobot', *self.gt), ('obstacle', *self.obst, 0.0)):
            m = PoseStamped()
            m.header.stamp, m.header.frame_id = now, name
            m.pose.position.x, m.pose.position.y = float(x), float(y)
            m.pose.orientation.z, m.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
            self.gt_pub.publish(m)
        if self.k % 6 == 0:                                       # ~8 Hz like the simulated RPLidar
            r, amin, inc = geom.raycast(self.gt, self.blocks, circles=[(self.obst[0], self.obst[1], worlds.OBSTACLE_RADIUS)])
            r = np.where(np.isfinite(r), r + self.rng.normal(0, geom.SIM_LIDAR_STDDEV, len(r)), np.inf)
            s = LaserScan()
            s.header.stamp, s.header.frame_id = now, 'lidar_link'
            s.angle_min, s.angle_increment = float(amin), float(inc)
            s.angle_max = float(amin + inc * (len(r) - 1))
            s.range_min, s.range_max = 0.15, 12.0
            s.ranges = r.astype(np.float32).tolist()
            self.scan_pub.publish(s)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--variant', required=True)
    ap.add_argument('--pose', required=True)
    a = ap.parse_args()
    rclpy.init()
    rclpy.spin(FakeWorld(a.variant, [float(v) for v in a.pose.split(',')]))


if __name__ == '__main__':
    main()
