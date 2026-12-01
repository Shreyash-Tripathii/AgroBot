#!/usr/bin/env python3
"""test_map_switch.py : load Env B then Env A into the RUNNING map_server (no relaunch, no motion) and show that /map and the costmap follow"""
import os, sys, time
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from real_lib import *
rclpy.init(); n = Real(); got = {}
q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
for name, topic in (('map', '/map'), ('gcm', '/global_costmap/costmap')): n.create_subscription(OccupancyGrid, topic, lambda m, k=name: got.__setitem__(k, m), q)
def show(tag):
    n.spin_for(3.0)
    for k in ('map', 'gcm'):
        m = got.get(k); print(f'{tag:>8s} {k:3s}: ' + (f'{m.info.width}x{m.info.height} origin ({m.info.origin.position.x:.3f},{m.info.origin.position.y:.3f})' if m else 'none'))
show('initial')
for env in ('B', 'A'):
    print('load_map', env, '->', n.load_map(env)); show(f'Env {env}')
