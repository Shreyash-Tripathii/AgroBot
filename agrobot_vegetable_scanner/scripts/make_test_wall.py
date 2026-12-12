#!/usr/bin/env python3
"""Write a tiny synthetic voxel map: a 4 cm thick wall 16 cm to the left of the origin (x -0.6..0.3, z 0..0.45 m).

  ros2 run agrobot_vegetable_scanner make_test_wall.py /tmp/wall_map
  ros2 run agrobot_vegetable_scanner voxel_map_server.py --ros-args -p map:=/tmp/wall_map -p frame:=odom -p use_sim_time:=true

Within reach of the arm (it reaches ~0.3 m), so MoveIt must reject arm poses that touch it: see check_moveit_wall.py.
"""
import os
import sys

import numpy as np

out = sys.argv[1] if len(sys.argv) > 1 else "/tmp/wall_map"
res, origin = 0.02, np.array([-0.6, -0.6, 0.0])
occ = [(i, j, k) for i in range(45) for k in range(22) for j in (38, 39)]          # y = 0.16 .. 0.20
os.makedirs(out, exist_ok=True)
np.savez(os.path.join(out, "voxels.npz"), occ=np.array(occ, np.uint16), origin=origin, res=res,
         shape=np.array([100, 100, 40]), poses="synthetic")
print(f"{len(occ)} voxels -> {out}/voxels.npz")
