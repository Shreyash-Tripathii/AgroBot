#!/usr/bin/env python3
import argparse, os, sys
import rclpy
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from real_lib import *
ap = argparse.ArgumentParser(); ap.add_argument('--env', required=True); a = ap.parse_args()
rclpy.init(); n = Real(); ok = localize(n, a.env); print('LOCALIZED' if ok else 'NOT LOCALIZED - give one rough 2D Pose Estimate in RViz/Foxglove on /initialpose', n.amcl, n.sig)
