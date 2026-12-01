#!/usr/bin/env python3
"""dump_scan.py out.json : one scan + lidar pose in base + AMCL pose (diagnostics, no motion)"""
import json, os, sys
import rclpy
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from real_lib import *
rclpy.init(); n = Real(); n.wait_data(); n.spin_for(1.5)
s = n.scan; json.dump(dict(ranges=[float(r) if r == r and abs(r) < 1e9 else None for r in s.ranges], angle_min=s.angle_min, inc=s.angle_increment, frame=s.header.frame_id,
                           lidar_in_base=list(n.lidar_in_base()), lidar_in_map=list(n.lidar_in_map()), amcl=n.amcl, sig=n.sig), open(sys.argv[1], 'w'))
print('ok', n.amcl, n.sig, s.header.frame_id, len(s.ranges))
