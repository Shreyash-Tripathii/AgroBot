#!/usr/bin/env python3
"""One measured trial (Task 2, 2.4). Importable; CLI: run_trial.py --env A --planner NAVFN|ASEMRA --trial N"""
import argparse, json, math, os, sys, time
import numpy as np, rclpy
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'common'))
from real_lib import *
from log_resources import ResourceLogger
from trial_common import start_bag, stop_bag, write_result
BAG_TOPICS = ['/plan', '/odometry/filtered', '/agrobot_base_controller/odom', '/amcl_pose', '/cmd_vel', '/scan', '/tf', '/tf_static',
              '/navigate_to_pose/_action/status', '/behavior_tree_log', '/initialpose']

def run_trial(node, env, planner, trial, record=True, log=print, extra_notes=''):
    Q = queries(env)['q1']; goal = Q['goal']
    ok, e0, a0 = at_start(node, env)
    if not ok: log(f'precondition failed: not at S1 within tolerance ({100*e0:.1f} cm, {a0:.1f} deg) or AMCL not converged'); return None
    node.stop(); outdir = f'{ROOT}/raw/R1/{env}/{planner}/q1_t{trial}'
    if record: os.makedirs(outdir, exist_ok=True)
    # ---- settle (stationary), calibrate self-hit beams, quick map residual in the last 3 s
    log(f'  settling {ROBOT["settle_s"]} s (stationary) ...'); p0 = node.amcl; bound = None; calib = None; t0 = time.time(); moved = False
    while time.time() - t0 < ROBOT['settle_s'] - ROBOT['map_check']['window_s']:
        rclpy.spin_once(node, timeout_sec=0.05)
        if node.scan is not None:
            if bound is None: lib = node.lidar_in_base(); dx, dy, bound, th = beam_geometry(node.scan, lib)
            c = beam_clearance(node.scan.ranges, bound); calib = c if calib is None else np.minimum(calib, c)
        if node.amcl and math.hypot(node.amcl[0] - p0[0], node.amcl[1] - p0[1]) > 0.03: moved = True
    if moved: log('  robot moved while settling - trial not started'); return None
    resid = map_residuals(node, env) or {}
    mask = calib < ROBOT['self_hit_margin_m'] if calib is not None else np.zeros(1, bool)
    start_pose = node.amcl; start_sig = node.sig
    # ---- recording
    bag = None; resl = None
    if record:
        bag = start_bag(f'{outdir}/bag', BAG_TOPICS); resl = ResourceLogger(f'{ROOT}/raw/R3/{env}_{planner}_t{trial}.csv'); resl.start()
        if planner == 'ASEMRA': node.set_param('ASEMRA.log_dir', f'{outdir}/plugin')
    if planner == 'ASEMRA': node.set_param('ASEMRA.random_seed', int(trial))
    node.spin_for(1.5); node.buf = {k: [] for k in node.buf}; node.plans = []; node.rec = record
    pad = ROBOT['contact_pad_m']; hl, hw = ROBOT['footprint']['length_m'] / 2 + pad, ROBOT['footprint']['width_m'] / 2 + pad; lx, ly, _ = lib
    flags = dict(contact_auto=False, contact_operator=False, interference=False); clr_min = [np.inf]; last_scan = [None]
    def monitor():
        for k in Keys.poll():
            if k == 'c': flags['contact_operator'] = True; log('  [operator] contact marked')
            if k == 'i': flags['interference'] = True; log('  [operator] interference marked (trial will be invalid)')
            if k == 'x': return True
        s = node.scan
        if s is not None and s is not last_scan[0]:
            last_scan[0] = s; r = np.array(s.ranges, float); okb = np.isfinite(r) & (r > 0.05) & ~mask[:len(r)]
            c = beam_clearance(r, bound); clr_min[0] = min(clr_min[0], float(np.min(np.where(okb, c, np.inf))))
            px, py = lx + r * dx, ly + r * dy; inside = okb & (np.abs(px) <= hl) & (np.abs(py) <= hw)
            if inside.any(): flags['contact_auto'] = True
        return False
    print(f'TRIAL {trial} STARTING - CAMERA ({env}, {planner})'); beep(1); node.spin_for(3.0)
    tg = time.time(); res = navigate(node, goal, bt_path(planner), ROBOT['nav_timeout_s'], key_cb=monitor, goal_yaw=0.0); t_goal = time.time() - tg
    node.stop(); node.rec = False
    if record: stop_bag(bag); resl.stop()
    if record and planner == 'ASEMRA': node.set_param('ASEMRA.log_dir', '')
    A = np.array(node.buf['amcl']); xy = A[:, 1:3] if len(A) else np.zeros((0, 2))
    length = float(np.hypot(*np.diff(xy, axis=0).T).sum()) if len(xy) > 1 else 0.0
    goal_err = float(math.hypot(node.amcl[0] - goal[0], node.amcl[1] - goal[1])) if node.amcl else float('nan')
    contact = flags['contact_auto'] or flags['contact_operator']
    if res['status'] == 4 and not contact: reason = 'none'
    elif contact: reason = 'contact'
    elif res['operator_abort']: reason = 'operator_abort'
    elif res['timed_out']: reason = 'timeout'
    elif 200 <= res['error_code'] < 300: reason = 'planner_fail'
    elif res['recoveries'] >= 3: reason = 'recovery_loop'
    else: reason = f"other:status={res['status']},error_code={res['error_code']}"
    se = pose_err(node, env) if False else (math.hypot(start_pose[0] - Q['start'][0], start_pose[1] - Q['start'][1]), math.degrees(wrap(start_pose[2] - Q['start'][2])))
    d = dict(env=env, planner=planner, trial=trial, valid=not flags['interference'], success=(reason == 'none'), contact_suspected=flags['contact_auto'], contact_operator=flags['contact_operator'],
             failure_reason=reason, time_to_goal_s=t_goal, nav2_status=res['status'], nav2_result_code=res['error_code'], recoveries_count=res['recoveries'], exec_length_m=length,
             exec_clear_min_m=None if not np.isfinite(clr_min[0]) else clr_min[0], goal_err_m=goal_err, route_class=route_class(env, xy), start_pose=list(start_pose),
             start_sigma=list(start_sig), start_err_vs_S1=dict(xy_m=se[0], yaw_deg=se[1]), map_residual_median_m=resid.get('median_m'), map_residual_p90_m=resid.get('p90_m'),
             plugin_commit=plugin_commit(), masked_self_hit_beams=int(mask.sum()), notes=extra_notes)
    if record:
        np.savez_compressed(f'{outdir}/track.npz', amcl=A, cmd=np.array(node.buf['cmd']), scan_t=np.array([s[0] for s in node.buf['scan']]),
                            scan=np.array([s[1] for s in node.buf['scan']]) if node.buf['scan'] else np.zeros((0, 0)), plan_t=np.array([p[0] for p in node.plans]),
                            plan_n=np.array([len(p[1]) for p in node.plans]), plan_xy=np.concatenate([p[1] for p in node.plans]) if node.plans else np.zeros((0, 2)))
        write_result(f'{outdir}/result.json', d)
    node.spin_for(ROBOT['goal_dwell_s'])
    return d

if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--env', required=True); ap.add_argument('--planner', required=True); ap.add_argument('--trial', type=int, required=True); ap.add_argument('--no-record', action='store_true')
    a = ap.parse_args(); rclpy.init(); n = Real(); n.wait_data(); r = run_trial(n, a.env, a.planner, a.trial, record=not a.no_record); print(json.dumps(r, indent=1, default=float) if r else 'trial not started')
