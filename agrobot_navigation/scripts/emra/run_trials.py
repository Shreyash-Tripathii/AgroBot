#!/usr/bin/env python3
"""NavigateToPose trials against a RUNNING Gazebo + Nav2 stack (the stack is started by the t3/t4 shell scripts).

For every goal x repeat: teleport the robot to the start (gz set_pose), set AMCL with /initialpose, clear both
costmaps, send the goal with Nav2's default behaviour tree and record

  results/trials.csv            one row per trial (status, time, path length, command rate, missed cycles, ...)
  results/tracks/<id>.csv       t, x, y, yaw (map frame, 20 Hz), cmd_v, cmd_w
  results/emra/<id>.csv         per-cycle controller stats (EMRA only): total_ms, opt_ms, iterations, ...

Resumable: trials whose tracks/<id>.csv already exists are skipped.

  run_trials.py --controller emra --out DIR [--goals 0,1,2] [--repeats 3] [--goal-file F] [--world agro_maze]
"""
import argparse
import csv
import math
import os
import subprocess
import sys
import time

import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64MultiArray
from tf2_ros import Buffer, TransformListener

STATUS = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}
CSV_COLS = ['trial', 'controller', 'goal_id', 'repeat', 'status', 'error_code', 'duration_s', 'path_len_m',
            'goal_err_m', 'recoveries', 'cmd_rate_hz', 'cmd_gap_max_ms', 'cmd_missed_pct', 'ctrl_cpu_pct',
            'opt_ms_p50', 'opt_ms_p99', 'total_ms_p50', 'total_ms_p99', 'iter_mean', 'reset_err_m', 'wall_s']


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def pct(v, p):
    if not v:
        return float('nan')
    s = sorted(v)
    k = p * (len(s) - 1)
    i = int(k)
    f = k - i
    return s[i] * (1 - f) + s[min(i + 1, len(s) - 1)] * f


CPU_CMD = 'p=$(pgrep -f "[l]ib/nav2_controller/controller_server" | head -1); [ -n "$p" ] && cut -d")" -f2 /proc/$p/stat | awk \'{print $12+$13}\''


def cpu_ticks(remote=None):
    """utime+stime ticks of controller_server (on the remote host in HIL). Matched by full path: a name match misses it."""
    cmd = ['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5', remote, CPU_CMD] if remote else ['bash', '-c', CPU_CMD]
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=15).stdout.strip()
        return int(out) if out else None
    except Exception:
        return None


class Runner(Node):
    def __init__(self, a):
        super().__init__('emra_trials', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, bool(a.sim_time))])
        self.a = a
        self.tfb = Buffer()
        self.tfl = TransformListener(self.tfb, self)
        self.cmd = []          # (t, v, w)
        self.stats = []
        self.amcl = None
        self.recording = False
        self.create_subscription(Twist, '/cmd_vel_nav', self.on_cmd, 10)
        self.create_subscription(Float64MultiArray, '/emra_stats', lambda m: self.stats.append(list(m.data)) if self.recording else None, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.speed_pub = self.create_publisher(SpeedLimit, '/speed_limit', 10)
        self.clear = [self.create_client(ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap'),
                      self.create_client(ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')]
        self.ac = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, m):
        if self.recording:
            self.cmd.append((self.now(), m.linear.x, m.angular.z))

    def on_amcl(self, m):
        p = m.pose.pose
        self.amcl = (p.position.x, p.position.y, yaw_of(p.orientation))

    def pub_speed(self):
        if self.a.speed_limit > 0:
            m = SpeedLimit()
            m.speed_limit = float(self.a.speed_limit)
            m.percentage = False
            self.speed_pub.publish(m)

    def spin_for(self, s):
        t0 = time.time()
        while time.time() - t0 < s:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_future(self, fut, timeout):
        t0 = time.time()
        while not fut.done() and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
        return fut.result() if fut.done() else None

    def pose_now(self):
        try:
            t = self.tfb.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            return (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))
        except Exception:
            return None

    def reset(self, start):
        """gz set_pose + /initialpose + costmap clear; returns the AMCL error against the start pose in m."""
        x, y, yaw = start
        req = f'name: "agrobot", position: {{x: {x}, y: {y}, z: 0.05}}, orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}'
        subprocess.run(['gz', 'service', '-s', f'/world/{self.a.world}/set_pose', '--reqtype', 'gz.msgs.Pose',
                        '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', req],
                       capture_output=True, timeout=20)
        self.spin_for(1.0)
        for _ in range(3):
            m = PoseWithCovarianceStamped()
            m.header.frame_id = 'map'
            m.header.stamp = self.get_clock().now().to_msg()
            m.pose.pose.position.x, m.pose.pose.position.y = x, y
            m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            m.pose.covariance[0] = m.pose.covariance[7] = 0.05 ** 2
            m.pose.covariance[35] = 0.03 ** 2
            self.init_pub.publish(m)
            self.spin_for(0.4)
        self.spin_for(2.0)
        for c in self.clear:
            if c.wait_for_service(timeout_sec=3.0):
                self.wait_future(c.call_async(ClearEntireCostmap.Request()), 5)
        self.spin_for(1.5)
        p = self.pose_now()
        return math.hypot(p[0] - x, p[1] - y) if p else float('nan')

    def run_trial(self, trial, ctrl, gid, rep, g):
        start, goal = g['start'], g['goal']
        w0 = time.time()
        if start is None:                      # real robot: the operator placed it, nothing to reset
            rerr = 0.0
            for c in self.clear:
                if c.wait_for_service(timeout_sec=3.0):
                    self.wait_future(c.call_async(ClearEntireCostmap.Request()), 5)
            self.spin_for(3.0)
        else:
            rerr = self.reset(start)
        if not rerr < 0.5:
            return None, f'reset failed (pose error {rerr})'
        self.cmd, self.stats = [], []
        self.pub_speed()
        tick0 = cpu_ticks(self.a.remote)
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.pose.position.x, goal_msg.pose.pose.position.y = goal[0], goal[1]
        goal_msg.pose.pose.orientation.z, goal_msg.pose.pose.orientation.w = math.sin(goal[2] / 2), math.cos(goal[2] / 2)
        rec = [0]
        self.recording = True
        t_start = self.now()
        wall_start = time.time()
        fut = self.ac.send_goal_async(goal_msg, feedback_callback=lambda m: rec.__setitem__(0, max(rec[0], m.feedback.number_of_recoveries)))
        gh = self.wait_future(fut, 10)
        if gh is None or not gh.accepted:
            self.recording = False
            return None, 'goal rejected'
        res_f = gh.get_result_async()
        track = []
        timeout = max(60.0, self.a.timeout_factor * g['cells'] * 2.4 / max(0.05, self.a.ref_speed) + 60.0)
        t_last = 0.0
        while not res_f.done() and time.time() - w0 < timeout + 30:
            rclpy.spin_once(self, timeout_sec=0.02)
            t = self.now()
            if int(t) != int(t_last) and self.a.speed_limit > 0:
                self.pub_speed()
            if t - t_last >= 0.05:
                t_last = t
                p = self.pose_now()
                if p:
                    last = self.cmd[-1] if self.cmd else (t, 0.0, 0.0)
                    track.append((t - t_start, p[0], p[1], p[2], last[1], last[2]))
            if self.now() - t_start > timeout:
                gh.cancel_goal_async()
                break
        self.recording = False
        done = res_f.done()
        if not done:
            self.wait_future(res_f, 5)
        res = res_f.result() if res_f.done() else None
        dur = self.now() - t_start
        ticks1 = cpu_ticks(self.a.remote)
        cpu = float('nan')
        if tick0 is not None and ticks1 is not None and dur > 0:
            cpu = 100.0 * (ticks1 - tick0) / 100.0 / max(1e-3, time.time() - wall_start)
        status = STATUS.get(res.status, str(res.status)) if res else 'TIMEOUT'
        if res and res.status == 5 and dur > timeout:
            status = 'TIMEOUT'
        plen = sum(math.hypot(track[i][1] - track[i - 1][1], track[i][2] - track[i - 1][2]) for i in range(1, len(track)))
        p = self.pose_now()
        gerr = math.hypot(p[0] - goal[0], p[1] - goal[1]) if p else float('nan')
        ts = [c[0] for c in self.cmd]
        gaps = [(ts[i] - ts[i - 1]) * 1000 for i in range(1, len(ts))]
        rate = (len(ts) - 1) / (ts[-1] - ts[0]) if len(ts) > 2 and ts[-1] > ts[0] else float('nan')
        st = self.stats
        row = dict(trial=trial, controller=ctrl, goal_id=gid, repeat=rep, status=status,
                   error_code=getattr(res.result, 'error_code', '') if res else '', duration_s=round(dur, 2),
                   path_len_m=round(plen, 2), goal_err_m=round(gerr, 3), recoveries=rec[0],
                   cmd_rate_hz=round(rate, 2), cmd_gap_max_ms=round(max(gaps), 1) if gaps else '',
                   cmd_missed_pct=round(100.0 * sum(1 for x in gaps if x > 75.0) / len(gaps), 2) if gaps else '',
                   ctrl_cpu_pct=round(cpu, 1), reset_err_m=round(rerr, 3), wall_s=round(time.time() - w0, 1),
                   opt_ms_p50=round(pct([s[1] for s in st], .5), 2) if st else '',
                   opt_ms_p99=round(pct([s[1] for s in st], .99), 2) if st else '',
                   total_ms_p50=round(pct([s[0] for s in st], .5), 2) if st else '',
                   total_ms_p99=round(pct([s[0] for s in st], .99), 2) if st else '',
                   iter_mean=round(sum(s[2] for s in st) / len(st), 1) if st else '')
        return (row, track, st), ''


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--controller', required=True, help='label written to the CSV (dwb | emra)')
    ap.add_argument('--out', required=True)
    ap.add_argument('--goals', default='all')
    ap.add_argument('--repeats', type=int, default=3)
    ap.add_argument('--goal-file', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'agrobot_gazebo', 'config', 'agro_maze_goals.yaml'))
    ap.add_argument('--world', default='agro_maze')
    ap.add_argument('--ref-speed', type=float, default=0.5, help='m/s used only to size the per-trial timeout')
    ap.add_argument('--timeout-factor', type=float, default=3.0)
    ap.add_argument('--sim-time', type=int, default=1)
    ap.add_argument('--rtf', type=float, default=1.0)
    ap.add_argument('--speed-limit', type=float, default=0.0, help='m/s sent on /speed_limit during the trial (0 = none)')
    ap.add_argument('--remote', default='', help='user@host where controller_server runs (HIL); empty = this machine')
    ap.add_argument('--real', action='store_true', help='real robot: no teleport / initialpose; one trial from where the robot stands')
    ap.add_argument('--goal-xy', default='', help='--real: goal "x,y,yaw" in the map frame')
    ap.add_argument('--name', default='real', help='--real: trial name prefix')
    a = ap.parse_args()
    if a.real:
        gx, gy, gyaw = [float(v) for v in a.goal_xy.split(',')]
        goals = [{'id': 0, 'start': None, 'goal': [gx, gy, gyaw], 'cells': 6}]
        a.sim_time = 0
        a.repeats = 1
        ids = [0]
    else:
        goals = yaml.safe_load(open(a.goal_file))['goals']
        ids = [g['id'] for g in goals] if a.goals == 'all' else [int(x) for x in a.goals.split(',')]
    os.makedirs(os.path.join(a.out, 'tracks'), exist_ok=True)
    os.makedirs(os.path.join(a.out, 'emra'), exist_ok=True)
    csv_path = os.path.join(a.out, 'trials.csv')
    new = not os.path.exists(csv_path)
    rclpy.init()
    node = Runner(a)
    print('[trials] waiting for navigate_to_pose ...', flush=True)
    if not node.ac.wait_for_server(timeout_sec=60):
        print('[trials] ERROR: navigate_to_pose action server not available - is the stack running?', flush=True)
        sys.exit(2)
    node.spin_for(3.0)
    total = len(ids) * a.repeats
    n = 0
    fails = 0
    with open(csv_path, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=CSV_COLS)
        if new:
            w.writeheader()
        for rep in range(a.repeats):
            for gid in ids:
                n += 1
                trial = f'{a.controller}_g{gid:02d}_r{rep}' if not a.real else f'{a.name}_{a.controller}'
                if os.path.exists(os.path.join(a.out, 'tracks', trial + '.csv')):
                    print(f'[trials] {n}/{total} {trial}: already done, skipping', flush=True)
                    continue
                g = next(x for x in goals if x['id'] == gid)
                print(f'[trials] {n}/{total} {trial}: start {g["start"][:2] if g["start"] else "(robot as placed)"} -> goal {g["goal"][:2]} ({g["cells"]} cells)', flush=True)
                out, why = node.run_trial(trial, a.controller, gid, rep, g)
                if out is None:
                    print(f'[trials]   SKIPPED: {why}', flush=True)
                    fails += 1
                    if fails >= 3:
                        print('[trials] ERROR: 3 trials in a row could not be started - stopping (look at the stack logs)', flush=True)
                        sys.exit(3)
                    continue
                fails = 0
                row, track, st = out
                w.writerow(row)
                f.flush()
                with open(os.path.join(a.out, 'tracks', trial + '.csv'), 'w') as tf:
                    tf.write('t,x,y,yaw,cmd_v,cmd_w\n')
                    for r in track:
                        tf.write(','.join(f'{v:.4f}' for v in r) + '\n')
                if st:
                    with open(os.path.join(a.out, 'emra', trial + '.csv'), 'w') as ef:
                        ef.write('total_ms,opt_ms,iterations,evaluations,t_max,cost,violation,warm,seed_best,v,w,remaining,escape,start_pen\n')
                        for r in st:
                            ef.write(','.join(f'{v:.4f}' for v in r) + '\n')
                print(f'[trials]   {row["status"]} in {row["duration_s"]} s, path {row["path_len_m"]} m, goal err {row["goal_err_m"]} m, '
                      f'cmd {row["cmd_rate_hz"]} Hz, missed {row["cmd_missed_pct"]} %', flush=True)
    print(f'[trials] finished {a.controller}: results in {a.out}', flush=True)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
