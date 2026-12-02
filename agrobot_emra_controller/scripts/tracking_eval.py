#!/usr/bin/env python3
"""How well does the local controller follow the plan it is given? Against a RUNNING Gazebo + Nav2 stack (world agro_maze).

For every goal: teleport the robot to the start, send NavigateToPose and record at 20 Hz the TRUE pose
(/ground_truth/poses), the command (/cmd_vel_nav) and the plan the controller currently follows (/plan, replaced by
/plan_smoothed when the smoother runs).

  tracking_eval.py --out DIR [--goals all|b0,b1,m0] [--repeats 1]

Metrics per goal (DIR/summary.json, DIR/summary.md, tracks in DIR/<goal>_r<n>.csv):
  xtrack      distance of the robot to the newest plan that is at least 1 s old (a brand-new plan starts at the robot,
              so measuring against it would hide the deviation)            mean / p95 / max (m)
  clear       smallest distance between the footprint rectangle and a map obstacle (m, 0 = contact)
  recoveries  behaviour-tree recoveries
  stops       times the robot stood still (v < 0.03) for more than 0.5 s on the way
  flips       replans that moved the next 4 m of the path by more than 0.5 m (the path switched side)
"""
import argparse
import csv
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Path
from tf2_msgs.msg import TFMessage

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from analyze_trials import load_edt          # noqa: E402
from run_trials import Runner, yaw_of        # noqa: E402

HX, HY = 0.1725, 0.1525                      # footprint half sizes
# bend goals: the straight line between start and goal runs through crates / drums in the yard of agro_maze
GOALS = {
    'b0': ([15.0, 14.5, 0.0], [23.4, 13.2, 0.0]),
    'b1': ([16.6, 11.2, 0.0], [23.6, 11.0, 0.0]),
    'b2': ([17.3, 15.7, -1.5708], [17.3, 10.2, -1.5708]),
    'b3': ([20.55, 15.9, -1.5708], [20.7, 10.1, -1.5708]),
    'm0': ([8.4, 18.0, 0.0], [6.0, 22.8, 3.1416]),          # maze goals 0, 1, 2 of agro_maze_goals.yaml
    'm1': ([13.2, 6.0, 0.0], [18.0, 8.4, 1.5708]),
    'm2': ([22.8, 1.2, 0.0], [34.8, 8.4, 1.5708]),
}


def poly_dist(p, poly):
    """Distance of point p to the polyline poly (N x 2)."""
    if len(poly) < 2:
        return float(np.hypot(*(poly[0] - p)))
    a, b = poly[:-1], poly[1:]
    d = b - a
    u = np.clip(((p - a) * d).sum(1) / np.maximum((d * d).sum(1), 1e-12), 0.0, 1.0)
    return float(np.min(np.hypot(*(a + u[:, None] * d - p).T)))


def head_of(poly, length):
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(poly, axis=0).T))])
    return poly[s <= length]


class Eval(Runner):
    def __init__(self, a):
        super().__init__(a)
        self.gt = None
        self.plans = []                       # (t, N x 2) newest last
        self.create_subscription(TFMessage, '/ground_truth/poses', self.on_gt, 10)
        self.create_subscription(Path, '/plan', self.on_plan, 10)
        self.create_subscription(Path, '/plan_smoothed', lambda m: self.on_plan(m, True), 10)
        edt, ox, oy, res = load_edt()
        self.edt, self.org, self.res = edt, (ox, oy), res
        xs, ys = np.linspace(-HX, HX, 9), np.linspace(-HY, HY, 9)
        self.rim = np.array([(x, y) for x in xs for y in ys if abs(abs(x) - HX) < 1e-6 or abs(abs(y) - HY) < 1e-6])

    def on_gt(self, m):
        pick = next((t for t in m.transforms if t.child_frame_id == 'agrobot'), m.transforms[0] if m.transforms else None)
        if pick:
            t = pick.transform
            self.gt = (t.translation.x, t.translation.y, yaw_of(t.rotation))

    def on_plan(self, m, smoothed=False):
        if not self.recording or len(m.poses) < 2:
            return
        poly = np.array([(p.pose.position.x, p.pose.position.y) for p in m.poses])
        t = self.now()
        if smoothed and self.plans and t - self.plans[-1][0] < 0.9:
            self.plans[-1] = (self.plans[-1][0], poly)      # the smoothed version replaces the raw plan of this replan
        else:
            self.plans.append((t, poly))

    def clearance(self, pose):
        x, y, th = pose
        c, s = math.cos(th), math.sin(th)
        px = x + c * self.rim[:, 0] - s * self.rim[:, 1]
        py = y + s * self.rim[:, 0] + c * self.rim[:, 1]
        i = np.clip(((px - self.org[0]) / self.res).astype(int), 0, self.edt.shape[1] - 1)
        j = np.clip(((py - self.org[1]) / self.res).astype(int), 0, self.edt.shape[0] - 1)
        return float(self.edt[j, i].min())

    def drive(self, name, start, goal, timeout):
        err = self.reset(start)
        if not err < 0.5:
            return None, f'reset failed (pose error {err})'
        self.cmd, self.plans = [], []
        msg = NavigateToPose.Goal()
        msg.pose.header.frame_id = 'map'
        msg.pose.pose.position.x, msg.pose.pose.position.y = goal[0], goal[1]
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(goal[2] / 2), math.cos(goal[2] / 2)
        rec = [0]
        self.recording = True
        t0 = self.now()
        gh = self.wait_future(self.ac.send_goal_async(
            msg, feedback_callback=lambda f: rec.__setitem__(0, max(rec[0], f.feedback.number_of_recoveries))), 10)
        if gh is None or not gh.accepted:
            self.recording = False
            return None, 'goal rejected'
        res = gh.get_result_async()
        track, t_last, w0 = [], 0.0, time.time()
        while not res.done() and self.now() - t0 < timeout and time.time() - w0 < 2 * timeout:
            rclpy.spin_once(self, timeout_sec=0.01)
            t = self.now()
            if t - t_last >= 0.05 and self.gt:
                t_last = t
                old = [p for tp, p in self.plans if t - tp >= 1.0] or [p for _, p in self.plans[:1]]
                xt = poly_dist(np.array(self.gt[:2]), old[-1]) if old else float('nan')
                v, w = (self.cmd[-1][1], self.cmd[-1][2]) if self.cmd else (0.0, 0.0)
                track.append((t - t0, *self.gt, v, w, xt, self.clearance(self.gt)))
        self.recording = False
        if not res.done():
            gh.cancel_goal_async()
            self.wait_future(res, 5)
        status = res.result().status if res.done() else 0
        a = np.array(track)
        xt = a[~np.isnan(a[:, 6]), 6]
        stops, run, moved = 0, 0.0, False
        for k in range(1, len(a)):
            dt = a[k, 0] - a[k - 1, 0]
            moved = moved or a[k, 4] > 0.1
            near = math.hypot(a[k, 1] - goal[0], a[k, 2] - goal[1]) < 0.4
            if moved and not near and a[k, 4] < 0.03:
                if run <= 0.5 < run + dt:
                    stops += 1
                run += dt
            else:
                run = 0.0
        flips = 0
        for (_, p), (_, q) in zip(self.plans[:-1], self.plans[1:]):
            h = head_of(q, 4.0)
            if len(h) > 3 and max(poly_dist(pt, p) for pt in h[::3]) > 0.5:
                flips += 1
        plen = float(np.hypot(*np.diff(a[:, 1:3], axis=0).T).sum())
        row = dict(goal=name, ok=status == 4, time_s=round(float(a[-1, 0]), 1), path_m=round(plen, 2),
                   speed=round(plen / max(0.1, float(a[-1, 0])), 3),
                   xtrack_mean=round(float(xt.mean()), 3), xtrack_p95=round(float(np.percentile(xt, 95)), 3),
                   xtrack_max=round(float(xt.max()), 3), clear_min=round(float(a[:, 7].min()), 3),
                   recoveries=rec[0], stops=stops, flips=flips, replans=len(self.plans))
        return (row, track), ''


def table(rows):
    keys = ['goal', 'ok', 'time_s', 'path_m', 'speed', 'xtrack_mean', 'xtrack_p95', 'xtrack_max', 'clear_min', 'recoveries', 'stops', 'flips']
    out = ['| ' + ' | '.join(keys) + ' |', '|' + '---|' * len(keys)]
    out += ['| ' + ' | '.join(str(r[k]) for k in keys) + ' |' for r in rows]
    n = max(1, len(rows))
    out.append(f"\ntotal: {sum(r['ok'] for r in rows)}/{len(rows)} reached, xtrack mean {sum(r['xtrack_mean'] for r in rows) / n:.3f} m, "
               f"mean p95 {sum(r['xtrack_p95'] for r in rows) / n:.3f} m, worst max {max((r['xtrack_max'] for r in rows), default=0):.3f} m, "
               f"min clearance {min((r['clear_min'] for r in rows), default=0):.3f} m, recoveries {sum(r['recoveries'] for r in rows)}, "
               f"stops {sum(r['stops'] for r in rows)}, flips {sum(r['flips'] for r in rows)}, time {sum(r['time_s'] for r in rows):.0f} s")
    return '\n'.join(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--out', required=True)
    ap.add_argument('--goals', default='all')
    ap.add_argument('--repeats', type=int, default=1)
    ap.add_argument('--timeout', type=float, default=90.0)
    ap.add_argument('--world', default='agro_maze')
    a = ap.parse_args()
    a.sim_time, a.remote, a.speed_limit = True, '', 0.0
    os.makedirs(a.out, exist_ok=True)
    rclpy.init()
    n = Eval(a)
    if not n.ac.wait_for_server(timeout_sec=60):
        sys.exit('navigate_to_pose not available')
    rows = []
    for rep in range(a.repeats):
        for name in (GOALS if a.goals == 'all' else a.goals.split(',')):
            start, goal = GOALS[name]
            r, why = n.drive(name, start, goal, a.timeout)
            if r is None:
                print(f'{name}: {why}', flush=True)
                continue
            row, track = r
            rows.append(row)
            print(json.dumps(row), flush=True)
            with open(os.path.join(a.out, f'{name}_r{rep}.csv'), 'w', newline='') as fh:
                w = csv.writer(fh)
                w.writerow(['t', 'x', 'y', 'th', 'v', 'w', 'xtrack', 'clear'])
                w.writerows([[round(float(v), 4) for v in t] for t in track])
            json.dump(rows, open(os.path.join(a.out, 'summary.json'), 'w'), indent=1)
    md = table(rows)
    open(os.path.join(a.out, 'summary.md'), 'w').write(md + '\n')
    print(md, flush=True)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
