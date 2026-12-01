#!/usr/bin/env python3
"""plan_probe.py ENV : ComputePathToPose S1->goal on the RUNNING sim stack, before and after clearing the global costmap; also counts costmap obstacle cells that are not in the static map"""
import math, sys, time, yaml, numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from PIL import Image
env = sys.argv[1]; Q = yaml.safe_load(open(f'/home/shreyash/emra_results/env_{env}/queries.yaml'))['q1']
rclpy.init(); n = Node('plan_probe', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)]); cm = [None]
n.create_subscription(OccupancyGrid, '/global_costmap/costmap', lambda m: cm.__setitem__(0, m), QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
ac = ActionClient(n, ComputePathToPose, 'compute_path_to_pose'); ac.wait_for_server(10)
clr = n.create_client(ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap'); clr.wait_for_service(10)
def spin(s):
    t = time.time()
    while time.time() - t < s: rclpy.spin_once(n, timeout_sec=0.1)
def plan(tag):
    g = ComputePathToPose.Goal(); g.use_start = True; g.planner_id = 'GridBased'
    for ps, (x, y) in ((g.start, Q['start'][:2]), (g.goal, Q['goal'][:2])): ps.header.frame_id = 'map'; ps.pose.position.x, ps.pose.position.y = x, y; ps.pose.orientation.w = 1.0
    f = ac.send_goal_async(g); rclpy.spin_until_future_complete(n, f, timeout_sec=10); r = f.result().get_result_async(); rclpy.spin_until_future_complete(n, r, timeout_sec=20)
    res = r.result().result; print(f'{tag:34s}: error_code {res.error_code:3d}  poses {len(res.path.poses):3d}', flush=True)
def stray(tag):
    spin(2.5); m = cm[0]; a = np.array(m.data).reshape(m.info.height, m.info.width); res = m.info.resolution
    y = yaml.safe_load(open(f'/home/shreyash/emra_results/env_{env}/map_real.yaml')); pgm = np.flipud(np.array(Image.open(f'/home/shreyash/emra_results/env_{env}/map_real.pgm')))
    occ = (255 - pgm) / 255 > 0.65; ox, oy = y['origin'][:2]
    leth = np.argwhere(a >= 99); bad = 0
    for r_, c_ in leth:
        x, yy = m.info.origin.position.x + (c_ + .5) * res, m.info.origin.position.y + (r_ + .5) * res
        i, j = int((yy - oy) / res), int((x - ox) / res)
        near = occ[max(i - 2, 0):i + 3, max(j - 2, 0):j + 3].any() if 0 <= i < occ.shape[0] and 0 <= j < occ.shape[1] else False
        bad += (not near)
    print(f'{tag:34s}: lethal cells in the global costmap {len(leth)}, of them NOT on a mapped wall: {bad}', flush=True)
spin(1.0); stray('right after localization'); plan('plan #1 (as the BT does it)'); plan('plan #2')
clr.call_async(ClearEntireCostmap.Request()); spin(3.0); stray('after clear_entirely_global_costmap'); plan('plan after clearing')
