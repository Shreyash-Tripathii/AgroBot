#!/usr/bin/env python3
"""Localization evaluation against Gazebo ground truth, on a RUNNING sim + Nav2 stack (EMRA localizer or AMCL).

  loc_eval.py --out DIR --label emra [--goals "x,y,yaw;x,y,yaw"] [--fix-timeout 120]

1. waits for the first map->base_footprint pose (time to fix, measured from the start of this script)
2. drives the goals one after the other with NavigateToPose (Nav2 default BT)
3. records ground truth (/ground_truth/poses, model "agrobot") and the estimate (TF map->base_footprint) at 20 Hz
Writes DIR/<label>_track.csv and DIR/<label>_summary.json and prints a summary.
The map frame must equal the Gazebo world frame (true for agro_maze: the map is generated from the world).
"""
import argparse
import csv
import json
import math
import os
import time

import rclpy
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def pct(v, p):
    if not v:
        return float('nan')
    s = sorted(v)
    return s[min(len(s) - 1, int(p * (len(s) - 1) + 0.5))]


class Eval(Node):
    def __init__(self):
        super().__init__('loc_eval', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.gt = None
        self.state = ''
        self.states = []
        self.tfb = Buffer()
        self.tfl = TransformListener(self.tfb, self)
        self.create_subscription(TFMessage, '/ground_truth/poses', self.on_gt, 10)
        self.create_subscription(String, '/emra_localizer/state', self.on_state,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.ac = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def on_gt(self, m):
        # ros_gz_bridge leaves the names empty for Pose_V; the robot is the only dynamic MODEL in the world and comes
        # first (the following entries are its links, relative to the model). Use the name when it is there.
        pick = next((t for t in m.transforms if t.child_frame_id == 'agrobot'), m.transforms[0] if m.transforms else None)
        if pick is not None:
            t = pick
            self.gt = (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))

    def on_state(self, m):
        if m.data != self.state:
            self.states.append((time.time(), m.data))
        self.state = m.data

    def est(self):
        try:
            t = self.tfb.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            return (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))
        except Exception:
            return None

    def spin_for(self, s):
        t0 = time.time()
        while time.time() - t0 < s:
            rclpy.spin_once(self, timeout_sec=0.02)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--label', required=True)
    ap.add_argument('--goals', default='')
    ap.add_argument('--fix-timeout', type=float, default=120.0)
    ap.add_argument('--goal-timeout', type=float, default=240.0)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    rclpy.init()
    n = Eval()
    t0 = time.time()
    rows = []

    def sample(phase):
        e, g = n.est(), n.gt
        if e and g:
            rows.append([round(time.time() - t0, 3), phase, *[round(v, 4) for v in g], *[round(v, 4) for v in e],
                         round(math.hypot(e[0] - g[0], e[1] - g[1]), 4), round(abs(wrap(e[2] - g[2])), 4)])

    # ---- 1. time to the first fix ----
    fix_t = None
    while time.time() - t0 < a.fix_timeout:
        rclpy.spin_once(n, timeout_sec=0.05)
        if n.est() is not None and n.gt is not None:
            fix_t = time.time() - t0
            break
    if fix_t is None:
        print(f'[{a.label}] NO FIX within {a.fix_timeout:.0f} s (state: {n.state or "?"})', flush=True)
    else:
        n.spin_for(1.0)
        e, g = n.est(), n.gt
        print(f'[{a.label}] first fix after {fix_t:.1f} s: error {math.hypot(e[0]-g[0], e[1]-g[1]):.3f} m, '
              f'{math.degrees(abs(wrap(e[2]-g[2]))):.1f} deg (state {n.state or "n/a"})', flush=True)
    results = []
    if fix_t is not None and a.goals:
        if not n.ac.wait_for_server(timeout_sec=60):
            print('navigate_to_pose not available', flush=True)
        for k, gs in enumerate(a.goals.split(';')):
            gx, gy, gyaw = [float(v) for v in gs.split(',')]
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.pose.position.x, goal.pose.pose.position.y = gx, gy
            goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(gyaw / 2), math.cos(gyaw / 2)
            f = n.ac.send_goal_async(goal)
            while not f.done():
                rclpy.spin_once(n, timeout_sec=0.05)
            gh = f.result()
            rf = gh.get_result_async()
            ts = time.time()
            last = 0.0
            while not rf.done() and time.time() - ts < a.goal_timeout:
                rclpy.spin_once(n, timeout_sec=0.02)
                if time.time() - last >= 0.05:
                    last = time.time()
                    sample(f'goal{k}')
            status = rf.result().status if rf.done() else 'TIMEOUT'
            if not rf.done():
                gh.cancel_goal_async()
            g = n.gt
            results.append({'goal': [gx, gy, gyaw], 'status': status, 'time_s': round(time.time() - ts, 1),
                            'true_goal_err_m': round(math.hypot(g[0] - gx, g[1] - gy), 3) if g else None})
            print(f'[{a.label}] goal {k} ({gx:.1f}, {gy:.1f}): status {status} (4 = succeeded) in {time.time()-ts:.1f} s', flush=True)
    with open(os.path.join(a.out, f'{a.label}_track.csv'), 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['t', 'phase', 'gt_x', 'gt_y', 'gt_th', 'est_x', 'est_y', 'est_th', 'err_m', 'err_rad'])
        w.writerows(rows)
    errs = [r[-2] for r in rows]
    aerr = [math.degrees(r[-1]) for r in rows]
    summ = {'label': a.label, 'time_to_fix_s': fix_t, 'samples': len(rows),
            'err_mean_m': sum(errs) / len(errs) if errs else None, 'err_p95_m': pct(errs, .95), 'err_max_m': max(errs) if errs else None,
            'head_mean_deg': sum(aerr) / len(aerr) if aerr else None, 'head_p95_deg': pct(aerr, .95), 'head_max_deg': max(aerr) if aerr else None,
            'states': [(round(t - t0, 1), s) for t, s in n.states], 'goals': results}
    json.dump(summ, open(os.path.join(a.out, f'{a.label}_summary.json'), 'w'), indent=1)
    if errs:
        print(f'[{a.label}] tracking over {len(rows)} samples: position error mean {summ["err_mean_m"]:.3f} m, '
              f'p95 {summ["err_p95_m"]:.3f} m, max {summ["err_max_m"]:.3f} m | heading mean {summ["head_mean_deg"]:.2f} deg, '
              f'p95 {summ["head_p95_deg"]:.2f} deg, max {summ["head_max_deg"]:.2f} deg', flush=True)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
