#!/usr/bin/env python3
"""G6: end-to-end NavigateToPose trials in Gazebo (full Nav2, AMCL on map_sim). The Gazebo world, the Nav2 launch and the gt bridge
must be running (scripts/sim/run_g6.sh does that). Planner order is shuffled per (env, query, trial); the robot is reset by
gz set_pose + /initialpose + costmap clearing before every trial; a rosbag and an npz track are written per trial.
  run_nav_trials_sim.py --env A --planners NAVFN,SMAC2D,THETA,ASEMRA,PSO --queries q1,q2,q3 --trials 20"""
import argparse, glob, json, math, os, random, subprocess, sys, time
import numpy as np, yaml
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Path
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter as RParam
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
sys.path.insert(0, os.path.join(os.path.dirname(__file__), 'common'))
from trial_common import BAG_TOPICS_SIM, classify, load_blocks, min_gap_to_blocks, start_bag, stop_bag, write_result

ROOT = os.path.expanduser('~/emra_results')
EMRA_FAMILY = {'ASEMRA', 'MRA', 'PSO', 'GWO', 'WOA', 'EMRA_RAND', 'SEED_ONLY'}
TIMEOUT_S = 180.0

def yaw_of(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

class Runner(Node):
    def __init__(self, env):
        super().__init__('g6_runner', parameter_overrides=[RParam('use_sim_time', RParam.Type.BOOL, True)])
        self.env = env
        self.gt = None; self.amcl = None; self.amcl_cov = None
        self.rec = False; self.buf = {k: [] for k in ('gt', 'amcl', 'cmd', 'scan', 'odom')}; self.plans = []
        self._last_gt_t = -1.0
        self.create_subscription(TFMessage, '/gt/pose_info', self.on_gt, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Path, '/plan', self.on_plan, 10)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.set_client = self.create_client(SetParameters, '/planner_server/set_parameters')
        self.clear_g = self.create_client(ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap')
        self.clear_l = self.create_client(ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_nav', 10)

    def now(self): return self.get_clock().now().nanoseconds * 1e-9
    def on_gt(self, m):
        if not m.transforms: return
        t = self.now()
        tr = m.transforms[0].transform; self.gt = (tr.translation.x, tr.translation.y, yaw_of(tr.rotation))
        if self.rec and t - self._last_gt_t >= 0.05: self.buf['gt'].append((t, *self.gt)); self._last_gt_t = t
    def on_amcl(self, m):
        p = m.pose.pose; self.amcl = (p.position.x, p.position.y, yaw_of(p.orientation)); self.amcl_cov = (m.pose.covariance[0], m.pose.covariance[7], m.pose.covariance[35])
        if self.rec: self.buf['amcl'].append((self.now(), *self.amcl))
    def on_cmd(self, m):
        if self.rec: self.buf['cmd'].append((self.now(), m.linear.x, m.angular.z))
    def on_scan(self, m):
        if self.rec:
            r = np.array(m.ranges); r = np.where(np.isfinite(r) & (r >= m.range_min), r, np.inf); n = len(r)
            i90 = int(round((math.pi / 2 - m.angle_min) / m.angle_increment)) % n; i270 = int(round((-math.pi / 2 - m.angle_min) / m.angle_increment)) % n
            self.buf['scan'].append((self.now(), float(r.min()), float(r[i90]), float(r[i270])))
    def on_plan(self, m):
        if self.rec and m.poses: self.plans.append((self.now(), np.array([[p.pose.position.x, p.pose.position.y] for p in m.poses])))

    def spin_for(self, s):
        t0 = time.time()
        while time.time() - t0 < s: rclpy.spin_once(self, timeout_sec=0.05)
    def wait_future(self, fut, timeout):
        t0 = time.time()
        while not fut.done() and time.time() - t0 < timeout: rclpy.spin_once(self, timeout_sec=0.05)
        return fut.done()

    def set_seed(self, pid, seed):
        pv = ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=int(seed))
        f = self.set_client.call_async(SetParameters.Request(parameters=[Parameter(name=f'{pid}.random_seed', value=pv)])); self.wait_future(f, 5)

    def reset_robot(self, start):
        """gz set_pose + /initialpose + costmap clear; returns (ok, residual AMCL-vs-truth in m)"""
        x, y, yaw = start
        for _ in range(3):
            self.cmd_pub.publish(Twist())
            subprocess.run(['gz', 'service', '-s', f'/world/env_{self.env}/set_pose', '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req',
                            f'name: "agrobot", position: {{x: {x}, y: {y}, z: 0.05}}, orientation: {{z: {math.sin(yaw/2)}, w: {math.cos(yaw/2)}}}'],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            self.spin_for(1.5)
            m = PoseWithCovarianceStamped(); m.header.frame_id = 'map'; m.header.stamp = self.get_clock().now().to_msg()
            m.pose.pose.position.x, m.pose.pose.position.y = x, y; m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            m.pose.covariance[0] = m.pose.covariance[7] = 0.02; m.pose.covariance[35] = 0.01
            self.init_pub.publish(m); self.spin_for(2.5)
            for cl in (self.clear_g, self.clear_l): self.wait_future(cl.call_async(ClearEntireCostmap.Request()), 5)
            self.spin_for(2.0)
            if self.gt and self.amcl:
                err = math.hypot(self.gt[0] - x, self.gt[1] - y); aerr = math.hypot(self.amcl[0] - self.gt[0], self.amcl[1] - self.gt[1])
                if err < 0.08 and aerr < 0.12: return True, aerr
        return False, float('nan')

    def run_trial(self, planner, q, Q, k, outdir):
        start, goal = Q[q]['start'], Q[q]['goal']
        ok, aerr = self.reset_robot(start)
        if not ok: return None
        if planner in EMRA_FAMILY: self.set_seed(planner, k)
        os.makedirs(outdir, exist_ok=True)
        bag = start_bag(f'{outdir}/bag', BAG_TOPICS_SIM); self.spin_for(1.5)
        self.buf = {k_: [] for k_ in self.buf}; self.plans = []; self.rec = True
        g = NavigateToPose.Goal(); g.pose.header.frame_id = 'map'; g.pose.pose.position.x, g.pose.pose.position.y = goal[0], goal[1]
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(goal[2] / 2), math.cos(goal[2] / 2)
        g.behavior_tree = f'{ROOT}/configs/bt/navigate_to_pose_{planner}.xml'
        rec_max = [0]
        def fb(m): rec_max[0] = max(rec_max[0], m.feedback.number_of_recoveries)
        t0 = self.now(); w0 = time.time()
        gf = self.nav.send_goal_async(g, feedback_callback=fb); self.wait_future(gf, 10)
        gh = gf.result(); status, ecode, timed_out = 0, 0, False
        if gh is None or not gh.accepted: status, ecode = 6, 900
        else:
            rf = gh.get_result_async()
            while not rf.done():
                rclpy.spin_once(self, timeout_sec=0.05)
                if self.now() - t0 > TIMEOUT_S or time.time() - w0 > 3 * TIMEOUT_S: timed_out = True; break
            if timed_out:
                self.wait_future(gh.cancel_goal_async(), 10); self.spin_for(1.0)
                status = 5
            else: status = rf.result().status; ecode = int(rf.result().result.error_code)
        t_end = self.now(); self.cmd_pub.publish(Twist()); self.spin_for(0.5); self.rec = False; stop_bag(bag)
        gt = np.array(self.buf['gt']); d = {k_: np.array(v) for k_, v in self.buf.items()}
        collided_gap = min_gap_to_blocks(gt[:, 1:4], load_blocks(self.env), pad=0.01) if len(gt) else float('inf')
        collided = collided_gap <= 0.0
        loc = None
        if len(gt) and len(d['amcl']):
            ai = np.searchsorted(d['amcl'][:, 0], gt[:, 0]).clip(0, len(d['amcl']) - 1); loc = float(np.hypot(*(d['amcl'][ai, 1:3] - gt[:, 1:3]).T).max())
        reason = classify(status, ecode, timed_out, collided, rec_max[0], loc, planner_failed=(status == 6 and not len(self.plans)))
        goal_err = float(math.hypot(gt[-1, 1] - goal[0], gt[-1, 2] - goal[1])) if len(gt) else float('nan')
        length = float(np.hypot(*np.diff(gt[:, 1:3], axis=0).T).sum()) if len(gt) > 1 else 0.0
        np.savez_compressed(f'{outdir}/track.npz', gt=gt, amcl=d['amcl'], cmd=d['cmd'], scan=d['scan'],
                            plan_t=np.array([p[0] for p in self.plans]), plan_n=np.array([len(p[1]) for p in self.plans]),
                            plan_xy=np.concatenate([p[1] for p in self.plans]) if self.plans else np.zeros((0, 2)))
        res = dict(env=self.env, planner=planner, query=q, trial=k, success=(reason == 'none'), time_to_goal_s=float(t_end - t0), nav2_status=int(status), nav2_result_code=ecode,
                   recoveries_count=int(rec_max[0]), failure_reason=reason, goal_err_gt_m=goal_err, executed_length_m=length, min_gap_to_walls_m=float(collided_gap),
                   loc_err_max_m=loc, reset_amcl_err_m=aerr, seed=k if planner in EMRA_FAMILY else None, n_plans=len(self.plans))
        write_result(f'{outdir}/result.json', res)
        return res

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--env', required=True); ap.add_argument('--planners', required=True); ap.add_argument('--queries', default='q1,q2,q3')
    ap.add_argument('--trials', type=int, default=20); ap.add_argument('--out', default='raw/G6'); ap.add_argument('--first-trial', type=int, default=1)
    a = ap.parse_args()
    Q = yaml.safe_load(open(f'{ROOT}/env_{a.env}/queries.yaml'))
    rclpy.init(); n = Runner(a.env)
    if not n.nav.wait_for_server(timeout_sec=30): sys.exit('navigate_to_pose not available')
    n.spin_for(3)
    planners = a.planners.split(','); rng = random.Random(2026)
    for q in a.queries.split(','):
        for k in range(a.first_trial, a.first_trial + a.trials):
            order = planners[:]; rng.shuffle(order)
            for pl in order:
                outdir = f'{ROOT}/{a.out}/{a.env}/{pl}/{q}_t{k}'
                if os.path.exists(f'{outdir}/result.json'): continue
                for attempt in range(3):
                    r = n.run_trial(pl, q, Q, k, outdir)
                    if r: break
                    print(f'{a.env} {pl} {q} t{k}: reset failed (attempt {attempt + 1})', flush=True)
                print(f'{a.env} {pl:10s} {q} t{k:02d}: ' + (f"{r['failure_reason']:14s} {r['time_to_goal_s']:6.1f}s len {r['executed_length_m']:.2f} rec {r['recoveries_count']} gap {r['min_gap_to_walls_m']:.3f}" if r else 'NO RESULT'), flush=True)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
