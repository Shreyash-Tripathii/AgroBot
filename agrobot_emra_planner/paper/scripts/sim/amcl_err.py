#!/usr/bin/env python3
"""amcl_err.py ENV : AMCL pose vs the true S1 of the sim robot (spawned/reset at S1)"""
import math, sys, yaml, time
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
S = yaml.safe_load(open(f'/home/shreyash/emra_results/env_{sys.argv[1]}/queries.yaml'))['q1']['start']
rclpy.init(); n = Node('amcl_err'); p = [None]
def cb(m):
    q = m.pose.pose.orientation; p[0] = (m.pose.pose.position.x, m.pose.pose.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
n.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', cb, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
t = time.time()
while time.time() - t < 6: rclpy.spin_once(n, timeout_sec=0.1)
e = math.hypot(p[0][0] - S[0], p[0][1] - S[1]); a = abs((math.degrees(p[0][2] - S[2]) + 180) % 360 - 180)
print(f'AMCL ({p[0][0]:.2f}, {p[0][1]:.2f}, {math.degrees(p[0][2]):.0f} deg) vs S1 ({S[0]:.2f}, {S[1]:.2f}, {math.degrees(S[2]):.0f} deg): error {100*e:.0f} cm, {a:.0f} deg -> {"OK" if e < 0.25 and a < 20 else "WRONG POSE"}')
