#!/usr/bin/env python3
import argparse, json, os, sys
import rclpy
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from real_lib import *
ap = argparse.ArgumentParser(); ap.add_argument('--env', required=True); a = ap.parse_args()
rclpy.init(); n = Real(); n.wait_data(); r = reposition(n, a.env); print(json.dumps(r, default=float)); (beep(3) if not r['ok'] else None)
