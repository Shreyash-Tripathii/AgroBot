#!/usr/bin/env python3
"""map_check.py --env A : compare ~3 s of live /scan with map_real (median residual, p90, % unmapped clutter); writes env_X/map_check_<ts>.json"""
import argparse, json, os, sys
import rclpy
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from real_lib import *
ap = argparse.ArgumentParser(); ap.add_argument('--env', required=True); a = ap.parse_args()
rclpy.init(); n = Real(); n.wait_data(); r = map_check(n, a.env)
print(json.dumps(r, indent=1)); print({'ok': 'GO AHEAD', 'warn': 'GO AHEAD but log it (5-10 cm)', 'stop': 'STOP: > 10 cm - tell Shreyash (move blocks back or remap)'}.get(r['status'], r['status']))
