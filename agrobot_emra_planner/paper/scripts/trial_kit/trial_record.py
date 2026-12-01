#!/usr/bin/env python3
"""trial_record.py --env A|B --planner NAVFN|ASEMRA --n 01 --out DIR
Runs AFTER autonomy.launch.py (mode:=localization) is up and localized: records the start pose, settles, records a rosbag + an own track log
while the robot drives to the goal of the environment (queries.yaml q1) with Nav2's DEFAULT behaviour tree, then writes result.json."""
import argparse, json, math, os, select, sys, time
import numpy as np, rclpy
sys.path.insert(0, os.path.expanduser('~/emra_results/scripts/real')); sys.path.insert(0, os.path.expanduser('~/emra_results/scripts/common'))
from real_lib import *
from log_resources import ResourceLogger
from trial_common import start_bag, stop_bag
BAG_TOPICS = ['/plan', '/odometry/filtered', '/agrobot_base_controller/odom', '/amcl_pose', '/cmd_vel', '/scan', '/tf', '/tf_static', '/navigate_to_pose/_action/status',
              '/behavior_tree_log', '/initialpose', '/GridBased/emra_stats', '/GridBased/emra_seed']
ap = argparse.ArgumentParser(); ap.add_argument('--env', required=True); ap.add_argument('--planner', required=True); ap.add_argument('--n', required=True)
ap.add_argument('--out', required=True); ap.add_argument('--settle', type=float, default=10.0); a = ap.parse_args()
env, planner, N = a.env, a.planner, a.n
os.makedirs(a.out, exist_ok=True)
rclpy.init(); node = Real()
print('recorder: waiting for the navigate_to_pose action server ...', flush=True)
if not node.nav.wait_for_server(timeout_sec=40): sys.exit('navigate_to_pose action server not available (Nav2 not running?)')
print('recorder: waiting for AMCL pose and scan ...', flush=True)
if not node.wait_data(30): sys.exit('no AMCL pose / scan received')
Q = queries(env)['q1']; S1, goal = Q['start'], Q['goal']
# ---- start pose, settle (stationary), self-hit calibration, map residual
node.spin_for(1.0); lib = node.lidar_in_base(); dx, dy, bound, th = beam_geometry(node.scan, lib); calib = None; t0 = time.time()
print(f'settling {a.settle:.0f} s ...', flush=True)
while time.time() - t0 < max(a.settle - 3.0, 1.0):
    rclpy.spin_once(node, timeout_sec=0.05)
    if node.scan is not None:
        c = beam_clearance(node.scan.ranges, bound); calib = c if calib is None else np.minimum(calib, c)
# the localization spin paints stray obstacles into the global costmap (the lidar is projected with a not-yet-correct map->odom); they make planners fail
# (AS-EMRA: error 206 GOAL_OCCUPIED / 'no collision-free path') -> clear both costmaps and let them refill from the real scan before driving
print('clearing the costmaps (stray obstacles from the localization spin) ...', flush=True)
node.clear_costmaps(); node.spin_for(4.0)
resid = map_residuals(node, env, 3.0) or {}
mask = calib < ROBOT['self_hit_margin_m']
start_pose, start_sig = node.amcl, node.sig
start_err = (math.hypot(start_pose[0] - S1[0], start_pose[1] - S1[1]), abs(math.degrees(wrap(start_pose[2] - S1[2]))))
print(f'start pose x {start_pose[0]:.2f} y {start_pose[1]:.2f} yaw {math.degrees(start_pose[2]):.0f} deg | off S1 by {100*start_err[0]:.0f} cm, {start_err[1]:.0f} deg | map residual median {100*resid.get("median_m", float("nan")):.1f} cm', flush=True)
if start_err[0] > 0.30: print('!! the robot is more than 30 cm from S1 - the run is still recorded, with this offset noted', flush=True)
# ---- recording
bag = start_bag(f'{a.out}/bag', BAG_TOPICS); resl = ResourceLogger(f'{a.out}/resources.csv'); resl.start()
if planner == 'ASEMRA':
    node.set_param('GridBased.random_seed', int(N)); node.set_param('GridBased.log_dir', f'{a.out}/plugin')
node.spin_for(1.5); node.buf = {k: [] for k in node.buf}; node.plans = []; node.rec = True
pad = ROBOT['contact_pad_m']; hl, hw = ROBOT['footprint']['length_m'] / 2 + pad, ROBOT['footprint']['width_m'] / 2 + pad; lx, ly, _ = lib
flags = dict(contact_auto=False); clr_min = [np.inf]; last = [None]
def monitor():
    s = node.scan
    if s is not None and s is not last[0]:
        last[0] = s; r = np.array(s.ranges, float); okb = np.isfinite(r) & (r > 0.05) & ~mask[:len(r)]
        clr_min[0] = min(clr_min[0], float(np.min(np.where(okb, beam_clearance(r, bound), np.inf))))
        px, py = lx + r * dx, ly + r * dy
        if (okb & (np.abs(px) <= hl) & (np.abs(py) <= hw)).any(): flags['contact_auto'] = True
    return False
print(f'>>> TRIAL {env}/{planner}/{N}: driving to the goal ({goal[0]:.2f}, {goal[1]:.2f}) - START CAMERA / watch the robot', flush=True)
t_go = time.time(); res = navigate(node, goal, '', ROBOT['nav_timeout_s'], key_cb=monitor, goal_yaw=0.0); t_goal = time.time() - t_go
node.stop(); node.spin_for(2.0); node.rec = False; stop_bag(bag); resl.stop()
if planner == 'ASEMRA': node.set_param('GridBased.log_dir', '')
A = np.array(node.buf['amcl']); xy = A[:, 1:3] if len(A) else np.zeros((0, 2))
length = float(np.hypot(*np.diff(xy, axis=0).T).sum()) if len(xy) > 1 else 0.0
goal_err = float(math.hypot(node.amcl[0] - goal[0], node.amcl[1] - goal[1]))
contact = flags['contact_auto']
if res['status'] == 4 and not contact: reason = 'none'
elif contact: reason = 'contact'
elif res['timed_out']: reason = 'timeout'
elif 200 <= res['error_code'] < 300: reason = 'planner_fail'
elif res['recoveries'] >= 3: reason = 'recovery_loop'
else: reason = f"other:status={res['status']},error_code={res['error_code']}"
d = dict(env=env, planner=planner, trial=N, success=(reason == 'none'), contact_suspected=contact, contact_operator=False, failure_reason=reason, time_to_goal_s=t_goal, nav2_status=res['status'],
         nav2_result_code=res['error_code'], recoveries_count=res['recoveries'], exec_length_m=length, exec_clear_min_m=None if not np.isfinite(clr_min[0]) else clr_min[0], goal_err_m=goal_err,
         route_class=route_class(env, xy), start_pose=list(start_pose), start_sigma=list(start_sig), start_err_vs_S1=dict(xy_m=start_err[0], yaw_deg=start_err[1]),
         map_residual_median_m=resid.get('median_m'), map_residual_p90_m=resid.get('p90_m'), plugin_commit=plugin_commit(), plugin='GridBased=' + ('agrobot_emra_planner::EmraPlanner' if planner == 'ASEMRA' else 'NavfnPlanner'),
         masked_self_hit_beams=int(mask.sum()), costmaps_cleared_before_goal=True, notes='')
np.savez_compressed(f'{a.out}/track.npz', amcl=A, cmd=np.array(node.buf['cmd']), scan_t=np.array([s[0] for s in node.buf['scan']]),
                    scan=np.array([s[1] for s in node.buf['scan']]) if node.buf['scan'] else np.zeros((0, 0)), plan_t=np.array([p[0] for p in node.plans]),
                    plan_n=np.array([len(p[1]) for p in node.plans]), plan_xy=np.concatenate([p[1] for p in node.plans]) if node.plans else np.zeros((0, 2)))
json.dump(d, open(f'{a.out}/result.json', 'w'), indent=1, default=float)
print(f"\nRESULT: {'SUCCESS' if d['success'] else 'FAILURE (' + reason + ')'} | time {t_goal:.1f} s | length {length:.2f} m | min clearance {d['exec_clear_min_m']} | recoveries {res['recoveries']} | goal error {100*goal_err:.0f} cm | route {d['route_class']}", flush=True)
print("Contact seen by YOU that the script missed? type  c  + Enter within 10 s (otherwise just wait)", flush=True)
if select.select([sys.stdin], [], [], 10)[0]:
    if sys.stdin.readline().strip().lower().startswith('c'):
        d['contact_operator'] = True; d['success'] = False; d['failure_reason'] = 'contact'; json.dump(d, open(f'{a.out}/result.json', 'w'), indent=1, default=float); print('marked as contact')
with open(os.path.expanduser('~/trial_data/progress.csv'), 'a') as f:
    f.write(f"{env}_{planner}_{N},{time.strftime('%Y-%m-%d %H:%M:%S')},{d['success']},{d['failure_reason']},{t_goal:.1f},{length:.2f},{d['exec_clear_min_m']},{d['recoveries_count']}\n")
