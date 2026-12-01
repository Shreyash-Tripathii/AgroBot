#!/usr/bin/env python3
"""Task 2 analysis -> tables/tab_real*.csv, tab_sim2real.csv, tab_onboard_latency.csv, tab_resources.csv, start_repeatability.csv, figs/traj_real_A/B.pdf, latency_cdf.pdf
Input: raw/R1_rpi2_pull (copy of rpi2:~/trial_data). Step 1 organises it into raw/R1/<env>/<planner>/q1_t<N> and raw/R3/ and recovers the run whose files were cut off."""
import csv, glob, json, math, os, re, shutil, subprocess, sys
import numpy as np, yaml
from scipy.signal import savgol_filter
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'real_analysis'))
from tabutil import write_csv, mean, std, pct
from plotstyle import plt, COL, lab, W1
ROOT = os.path.expanduser('~/emra_results'); PULL = f'{ROOT}/raw/R1_rpi2_pull'
S1 = {e: yaml.safe_load(open(f'{ROOT}/env_{e}/queries.yaml'))['q1']['start'] for e in 'AB'}; G1 = {e: yaml.safe_load(open(f'{ROOT}/env_{e}/queries.yaml'))['q1']['goal'] for e in 'AB'}
SCAN = json.load(open(f'{ROOT}/run/scan1.json')); ANG = (SCAN['angle_min'], SCAN['inc']); LIDAR = SCAN['lidar_in_base']
FOOT = (0.345, 0.305)

def wrap(a): return (a + math.pi) % (2 * math.pi) - math.pi
def route_class(env, xy):
    xy = np.asarray(xy)
    if len(xy) < 2: return 'unknown'
    if env == 'B':
        m = (xy[:, 0] > 1.1) & (xy[:, 0] < 2.3)
        if m.any(): return 'above_U' if xy[m, 1].max() > 2.0 else ('below_U' if xy[m, 1].min() < 0.35 else 'through')
    else:
        m = (xy[:, 0] > 1.27) & (xy[:, 0] < 2.52)
        if m.any(): return 'above_L' if xy[m, 1].min() > 1.93 else ('below_L' if xy[m, 1].max() < 0.98 else 'between')
    return 'unknown'
def frechet(P, Q):
    n, m = len(P), len(Q); D = np.hypot(P[:, None, 0] - Q[None, :, 0], P[:, None, 1] - Q[None, :, 1]); ca = np.full((n, m), np.inf); ca[0, 0] = D[0, 0]
    for i in range(1, n): ca[i, 0] = max(ca[i - 1, 0], D[i, 0])
    for j in range(1, m): ca[0, j] = max(ca[0, j - 1], D[0, j])
    for i in range(1, n):
        for j in range(1, m): ca[i, j] = max(min(ca[i - 1, j], ca[i, j - 1], ca[i - 1, j - 1]), D[i, j])
    return float(ca[-1, -1])
def resample(p, step=0.1):
    p = np.asarray(p, float); d = np.hypot(*np.diff(p, axis=0).T); s = np.concatenate([[0], np.cumsum(d)])
    if s[-1] < 1e-6: return p[:1]
    ss = np.linspace(0, s[-1], max(2, int(s[-1] / step) + 1)); return np.stack([np.interp(ss, s, p[:, 0]), np.interp(ss, s, p[:, 1])], 1)

# ---------- scan geometry / clearance (same definition as the live recorder) ----------
def beam_bound(n):
    lx, ly, lyaw = LIDAR; th = ANG[0] + ANG[1] * np.arange(n) + lyaw; dx, dy = np.cos(th), np.sin(th); hl, hw = FOOT[0] / 2, FOOT[1] / 2
    with np.errstate(divide='ignore', invalid='ignore'):
        tx = np.where(dx > 0, (hl - lx) / dx, np.where(dx < 0, (-hl - lx) / dx, np.inf)); ty = np.where(dy > 0, (hw - ly) / dy, np.where(dy < 0, (-hw - ly) / dy, np.inf))
    return dx, dy, np.minimum(tx, ty)
def scan_metrics(scan_t, scans, t_ref):
    """min clearance over the drive and the automatic contact flag, self-hit beams masked from the first 1.5 s (robot at rest), padded footprint 2 cm"""
    n = scans.shape[1]; dx, dy, bound = beam_bound(n); lx, ly, _ = LIDAR
    def clr(r): r = np.asarray(r, float); ok = np.isfinite(r) & (r > 0.05); return np.where(ok, r - bound, np.inf), ok
    calib = None
    for t, r in zip(scan_t, scans):
        if t - scan_t[0] <= 1.5: c, _ = clr(r); calib = c if calib is None else np.minimum(calib, c)
    mask = calib < 0.04; cmin = np.inf; contact = False; hl, hw = FOOT[0] / 2 + 0.02, FOOT[1] / 2 + 0.02
    for t, r in zip(scan_t, scans):
        if t < t_ref: continue
        c, ok = clr(r); ok = ok & ~mask; cmin = min(cmin, float(np.min(np.where(ok, c, np.inf))))
        px, py = lx + np.asarray(r, float) * dx, ly + np.asarray(r, float) * dy
        if (ok & (np.abs(px) <= hl) & (np.abs(py) <= hw)).any(): contact = True
    return cmin, contact
def drive_window(cmd):
    m = (np.abs(cmd[:, 1]) > 1e-3) | (np.abs(cmd[:, 2]) > 1e-3); idx = np.nonzero(m)[0]
    return (cmd[idx[0], 0], cmd[idx[-1], 0]) if len(idx) else (cmd[0, 0], cmd[-1, 0])
def omega_metrics(cmd):
    t0, t1 = drive_window(cmd); m = (cmd[:, 0] >= t0) & (cmd[:, 0] <= t1); c = cmd[m]
    if len(c) < 12: return float('nan'), float('nan')
    tt = np.arange(c[0, 0], c[-1, 0], 0.05); w = np.interp(tt, c[:, 0], c[:, 2])
    jerk = savgol_filter(w, 9, 3, deriv=2, delta=0.05)          # angular jerk = d^2 omega / dt^2 of the commanded omega
    return float(np.mean(np.abs(w))), float(np.sqrt(np.mean(jerk ** 2)))
def replan_metrics(plan_t, plan_n, plan_xy):
    plans = []; o = 0
    for n in plan_n: plans.append(resample(plan_xy[o:o + n])); o += n
    d = [frechet(plans[i], plans[i + 1]) for i in range(len(plans) - 1) if len(plans[i]) > 1 and len(plans[i + 1]) > 1]
    return (float(np.mean(d)) if d else float('nan'), int(sum(x > 0.5 for x in d)), len(plans))
def log_time(logpath):
    """goal-sent -> 'Goal succeeded' from the nav2 log time stamps"""
    t_go = t_end = None
    for line in open(logpath, errors='ignore'):
        m = re.search(r'\[(\d{10}\.\d+)\]', line)
        if not m: continue
        if t_go is None and 'Begin navigating' in line: t_go = float(m.group(1))
        if 'Goal succeeded' in line: t_end = float(m.group(1))
    return (t_end - t_go) if (t_go and t_end) else float('nan')

# ---------- step 1: organise raw data, recover the cut-off run ----------
def organise():
    runs = []
    for d in sorted(glob.glob(f'{PULL}/[AB]_*_[0-9][0-9]')):
        env, pl, n = os.path.basename(d).split('_'); n = int(n); dst = f'{ROOT}/raw/R1/{env}/{pl}/q1_t{n}'
        if not os.path.exists(dst): os.makedirs(os.path.dirname(dst), exist_ok=True); shutil.copytree(d, dst)
        os.makedirs(f'{ROOT}/raw/R3', exist_ok=True)
        if os.path.getsize(f'{dst}/resources.csv') > 0: shutil.copy(f'{dst}/resources.csv', f'{ROOT}/raw/R3/{env}_{pl}_t{n}.csv')
        runs.append((env, pl, n, dst))
    if os.path.isdir(f'{PULL}/_failed') and not os.path.exists(f'{ROOT}/raw/R1_failed_attempts'): shutil.copytree(f'{PULL}/_failed', f'{ROOT}/raw/R1_failed_attempts')
    if os.path.exists(f'{PULL}/progress.csv'): shutil.copy(f'{PULL}/progress.csv', f'{ROOT}/raw/R1/progress_rpi2.csv')
    return runs

def load_run(env, pl, n, dst):
    notes = []; rj = f'{dst}/result.json'; npz = f'{dst}/track.npz'
    ok_json = os.path.getsize(rj) > 0 if os.path.exists(rj) else False; ok_npz = os.path.exists(npz) and os.path.getsize(npz) > 0
    if ok_json and ok_npz:
        r = json.load(open(rj)); t = dict(np.load(npz)); amcl = t['amcl']; cmd = t['cmd']; scan_t, scans = t['scan_t'], t['scan']
        plans = (t['plan_t'], t['plan_n'], t['plan_xy']); return r, amcl, cmd, scan_t, scans, plans, notes
    # recover from the (re-indexed) bag: files were cut off when the run ended
    import bagread
    meta = f'{dst}/bag/metadata.yaml'
    if not os.path.exists(meta) or os.path.getsize(meta) == 0:
        if os.path.exists(meta): os.remove(meta)
        subprocess.run(['bash', '-c', f'source /opt/ros/jazzy/setup.bash && ros2 bag reindex -s mcap {dst}/bag'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    b = bagread.read_bag(f'{dst}/bag'); amcl, cmd = b['amcl'], b['cmd']; scan_t, scans = b['scan_t'], b['scan']
    plans = (np.array([p[0] for p in b['plans']]), np.array([len(p[1]) for p in b['plans']]), np.concatenate([p[1] for p in b['plans']]) if b['plans'] else np.zeros((0, 2)))
    t0, t1 = drive_window(cmd); cl, contact = scan_metrics(scan_t, scans, t0)
    xy = amcl[:, 1:3]; length = float(np.hypot(*np.diff(xy[(amcl[:, 0] >= t0 - 1) & (amcl[:, 0] <= t1 + 1)], axis=0).T).sum())
    lt = log_time(f'{dst}/autonomy.log'); succeeded = 'Goal succeeded' in open(f'{dst}/autonomy.log', errors='ignore').read()
    sp = amcl[0, 1:4]; goal = G1[env]
    r = dict(env=env, planner=pl, trial=f'{n:02d}', success=bool(succeeded and not contact), contact_suspected=bool(contact), contact_operator=False, failure_reason='none' if (succeeded and not contact) else ('contact' if contact else 'unknown'),
             time_to_goal_s=lt if lt == lt else float(t1 - t0), nav2_status=4 if succeeded else -1, nav2_result_code=0, recoveries_count=int(open(f'{dst}/autonomy.log', errors='ignore').read().count('Running wait') + open(f'{dst}/autonomy.log', errors='ignore').read().count('Running spin') + open(f'{dst}/autonomy.log', errors='ignore').read().count('Running backup')),
             exec_length_m=length, exec_clear_min_m=None if not np.isfinite(cl) else float(cl), goal_err_m=float(math.hypot(amcl[-1, 1] - goal[0], amcl[-1, 2] - goal[1])), route_class=route_class(env, xy), start_pose=list(sp),
             start_sigma=list(amcl[0, 4:7]), start_err_vs_S1=dict(xy_m=float(math.hypot(sp[0] - S1[env][0], sp[1] - S1[env][1])), yaw_deg=float(abs(math.degrees(wrap(sp[2] - S1[env][2]))))),
             map_residual_median_m=None, costmaps_cleared_before_goal=True, reconstructed=True, notes='result.json and track.npz were cut off at the end of the run; reconstructed from the re-indexed rosbag and the nav2 log')
    notes.append('reconstructed from bag')
    json.dump(r, open(f'{dst}/result.json', 'w'), indent=1, default=float)
    np.savez_compressed(npz, amcl=amcl, cmd=cmd, scan_t=scan_t, scan=scans, plan_t=plans[0], plan_n=plans[1], plan_xy=plans[2])
    return r, amcl, cmd, scan_t, scans, plans, notes

def per_trial(runs):
    rows = []
    for env, pl, n, dst in runs:
        r, amcl, cmd, scan_t, scans, plans, notes = load_run(env, pl, n, dst)
        wmean, jerk = omega_metrics(cmd); dfd, sw, nplans = replan_metrics(*plans)
        st = r['start_err_vs_S1']; flags = []
        if env == 'A': flags.append('recorded before the costmap-clearing fix')
        if r.get('reconstructed'): flags.append('reconstructed from the recovered bag')
        if st['xy_m'] > 0.5: flags.append(f"start {100*st['xy_m']:.0f} cm from S1 - not comparable")
        rows.append(dict(env=env, planner=pl, trial=n, success=bool(r['success']), contact_auto=bool(r['contact_suspected']), contact_operator=bool(r.get('contact_operator')), failure_reason=r['failure_reason'],
                         time_to_goal_s=r['time_to_goal_s'], exec_length_m=r['exec_length_m'], exec_clear_min_m=r['exec_clear_min_m'], mean_abs_omega=wmean, rms_ang_jerk=jerk, recoveries=r['recoveries_count'],
                         goal_err_m=r['goal_err_m'], route_class=r['route_class'], start_err_xy_cm=100 * st['xy_m'], start_err_yaw_deg=st['yaw_deg'], replan_dfd_mean=dfd, route_switches=sw, n_plans=nplans,
                         map_residual_median_cm=None if r.get('map_residual_median_m') is None else 100 * r['map_residual_median_m'], comparable=(st['xy_m'] <= 0.5), flags='; '.join(flags),
                         _amcl=amcl, _dst=dst))
    return rows

def summarise(rows):
    out = []; ORDER = ('NAVFN', 'ASEMRA')
    for env in 'AB':
        for pl in ORDER:
            g = [r for r in rows if r['env'] == env and r['planner'] == pl]
            if not g: continue
            ok = [r for r in g if r['success']]; okc = [r for r in ok if r['comparable']]; row = dict(env=env, planner=pl, n_trials=len(g), n_success=len(ok), n_contacts=sum(r['contact_auto'] or r['contact_operator'] for r in g), n_metric_trials=len(okc))
            for k in ('time_to_goal_s', 'exec_length_m', 'exec_clear_min_m', 'mean_abs_omega', 'rms_ang_jerk', 'goal_err_m', 'replan_dfd_mean'):
                v = np.array([r[k] for r in okc if r[k] is not None and r[k] == r[k]], float); row[k + '_mean'] = mean(v); row[k + '_std'] = std(v)
            v = np.array([r['recoveries'] for r in g], float); row['recoveries_mean'] = mean(v); row['recoveries_std'] = std(v); row['recoveries_total'] = int(v.sum())
            rc = {}; [rc.__setitem__(r['route_class'], rc.get(r['route_class'], 0) + 1) for r in g]; row['route_classes'] = '; '.join(f'{k}: {v}' for k, v in sorted(rc.items()))
            row['reasons'] = '; '.join(f'{r["trial"]}:{r["failure_reason"]}' for r in g if not r['success']) or '-'
            row['note'] = 'Env A recorded before the costmap-clearing fix' if env == 'A' else ('metrics exclude trial 5 (start ~1 m from S1, recording recovered from a truncated bag)' if any(not r['comparable'] for r in g) else '')
            out.append(row)
    return out

def start_rep(rows):
    out = [dict(env=r['env'], planner=r['planner'], trial=r['trial'], start_err_xy_cm=r['start_err_xy_cm'], start_err_yaw_deg=r['start_err_yaw_deg']) for r in rows]
    for env in ('A', 'B', 'all'):
        g = [r for r in rows if env == 'all' or r['env'] == env]; x = np.array([r['start_err_xy_cm'] for r in g]); y = np.array([r['start_err_yaw_deg'] for r in g])
        out.append(dict(env=env, planner='SUMMARY', trial='', start_err_xy_cm=f'mean {x.mean():.1f} / median {np.median(x):.1f} / max {x.max():.1f}', start_err_yaw_deg=f'mean {y.mean():.1f} / median {np.median(y):.1f} / max {y.max():.1f}'))
    return out

def resources(rows):
    out = []
    for env in 'AB':
        for pl in ('NAVFN', 'ASEMRA'):
            cpu = []; rss = []; per = []
            for r in rows:
                if r['env'] == env and r['planner'] == pl:
                    f = f"{ROOT}/raw/R3/{env}_{pl}_t{r['trial']}.csv"
                    if os.path.exists(f) and os.path.getsize(f) > 20:
                        d = np.genfromtxt(f, delimiter=',', names=True)
                        if d.size > 5: cpu += list(d['cpu_percent']); rss += list(d['rss_mb']); per.append(float(np.mean(d['cpu_percent'])))
            if cpu: out.append(dict(env=env, planner=pl, n_runs=len(per), cpu_mean_pct=np.mean(cpu), cpu_p95_pct=np.percentile(cpu, 95), cpu_max_pct=np.max(cpu), rss_mean_mb=np.mean(rss), rss_max_mb=np.max(rss), note='planner_server, % of ONE core, whole run incl. idle replans'))
    return out

def latency():
    out = []; allt = {}
    for env in ('A', 'B', 'both'):
        t = []; parts = {'astar': [], 'voronoi': [], 'opt': [], 'snap': []}
        for f in glob.glob(f'{ROOT}/raw/R1/{"*" if env == "both" else env}/ASEMRA/q1_t*/plugin/*.json'):
            r = json.load(open(f))
            if r.get('success') and r.get('time_total_ms'): t.append(r['time_total_ms']); parts['astar'].append(r.get('time_astar_ms') or 0); parts['voronoi'].append(r.get('time_voronoi_ms') or 0); parts['opt'].append(r.get('time_opt_ms') or 0); parts['snap'].append(r.get('time_snapshot_edt_ms') or 0)
        if t:
            allt[env] = np.array(t); out.append(dict(env=env, planner='ASEMRA', source='plugin JSON logs of the live trials on the Pi 4 (1 Hz replans)', n_plans=len(t), median_ms=np.median(t), p95_ms=np.percentile(t, 95), max_ms=max(t), mean_ms=np.mean(t),
                                                 median_astar_ms=np.median(parts['astar']), median_voronoi_ms=np.median(parts['voronoi']), median_opt_ms=np.median(parts['opt']), median_snapshot_edt_ms=np.median(parts['snap'])))
    out.append(dict(env='both', planner='NAVFN', source='NOT MEASURED on the Pi (bench_onboard.sh was not run); Gazebo/desktop: ~0.2 ms median', n_plans='', median_ms='', p95_ms='', max_ms='', mean_ms=''))
    return out, allt

def sim_summary():
    """Gazebo G6 q1 results, the SAME metric definitions (|omega|, jerk from /cmd_vel; route class from the ground-truth path)"""
    res = {}
    for env in 'AB':
        for pl in ('NAVFN', 'ASEMRA'):
            L = []
            for f in sorted(glob.glob(f'{ROOT}/raw/G6/{env}/{pl}/q1_t*/result.json')):
                r = json.load(open(f)); d = np.load(os.path.dirname(f) + '/track.npz'); wm, jk = omega_metrics(d['cmd']); gt = d['gt']
                L.append(dict(success=r['success'], time=r['time_to_goal_s'], length=r['executed_length_m'], clear=None, recov=r['recoveries_count'], wm=wm, jk=jk, route=route_class(env, gt[:, 1:3]), gap=r['min_gap_to_walls_m']))
            res[(env, pl)] = L
    return res

def sim2real(rows, sim):
    out = []
    for env in 'AB':
        for pl in ('NAVFN', 'ASEMRA'):
            real = [r for r in rows if r['env'] == env and r['planner'] == pl and r['success'] and r['comparable']]; s = [x for x in sim[(env, pl)] if x['success']]
            row = dict(env=env, planner=pl, n_real=len(real), n_sim=len(s))
            for rk, sk, nm in (('time_to_goal_s', 'time', 'time_to_goal'), ('exec_length_m', 'length', 'exec_length'), ('mean_abs_omega', 'wm', 'mean_abs_omega'), ('rms_ang_jerk', 'jk', 'rms_ang_jerk')):
                rv = np.mean([r[rk] for r in real]); sv = np.mean([x[sk] for x in s]); row[f'{nm}_real'] = rv; row[f'{nm}_sim'] = sv; row[f'{nm}_rel_diff_pct'] = 100 * (rv - sv) / sv
            row['route_real'] = '; '.join(f'{k}:{v}' for k, v in sorted({c: sum(r['route_class'] == c for r in real) for c in set(r['route_class'] for r in real)}.items()))
            row['route_sim'] = '; '.join(f'{k}:{v}' for k, v in sorted({c: sum(x['route'] == c for x in s) for c in set(x['route'] for x in s)}.items()))
            out.append(row)
    # ranking agreement NAVFN vs ASEMRA (lower is better for time, length, |omega|, jerk)
    rank = []
    for env in 'AB':
        a = {r['planner']: r for r in out if r['env'] == env}
        for nm in ('time_to_goal', 'exec_length', 'mean_abs_omega', 'rms_ang_jerk'):
            rr = a['ASEMRA'][f'{nm}_real'] < a['NAVFN'][f'{nm}_real']; ss = a['ASEMRA'][f'{nm}_sim'] < a['NAVFN'][f'{nm}_sim']
            rank.append(dict(env=env, planner=f'RANKING {nm}', n_real='', n_sim='', time_to_goal_real=('ASEMRA lower' if rr else 'NAVFN lower') + ' (real)', time_to_goal_sim=('ASEMRA lower' if ss else 'NAVFN lower') + ' (sim)', time_to_goal_rel_diff_pct='match' if rr == ss else 'DIFFERENT'))
    return out + rank

def figures(rows):
    import yaml as _y; from PIL import Image
    for env in 'AB':
        d = f'{ROOT}/env_{env}/'; y = _y.safe_load(open(d + 'map_real.yaml')); pgm = np.flipud(np.array(Image.open(d + 'map_real.pgm'))); res = y['resolution']; ox, oy = y['origin'][:2]
        occ = (255.0 - pgm) / 255.0 > y['occupied_thresh']; fig, ax = plt.subplots(figsize=(W1 * 1.6, 2.7))
        ax.imshow(np.where(occ, 0.0, 0.93), cmap='gray', vmin=0, vmax=1, origin='lower', extent=[ox, ox + pgm.shape[1] * res, oy, oy + pgm.shape[0] * res])
        for pl in ('NAVFN', 'ASEMRA'):
            for i, r in enumerate([r for r in rows if r['env'] == env and r['planner'] == pl]):
                A = r['_amcl']; ax.plot(A[:, 1], A[:, 2], color=COL[pl], lw=1.6 if pl == 'ASEMRA' else 0.8, alpha=0.9, label=lab(pl) if i == 0 else None, ls=':' if not r['success'] else '-')
        ax.plot(*S1[env][:2], 'o', color='#009E73', ms=6, mec='k', zorder=6, label='S1'); ax.plot(*G1[env][:2], 's', color='#D55E00', ms=6, mec='k', zorder=6, label='G1')
        ax.set_aspect('equal'); ax.legend(frameon=False, fontsize=6, loc='lower left'); ax.set_title(f'Env {env}: executed AMCL trajectories (real robot; dotted = failed run)'); ax.tick_params(labelsize=6)
        plt.tight_layout(); plt.savefig(f'{ROOT}/figs/traj_real_{env}.pdf'); plt.close()

def main():
    os.makedirs(f'{ROOT}/tables', exist_ok=True); os.makedirs(f'{ROOT}/figs', exist_ok=True)
    runs = organise(); rows = per_trial(runs); clean = [{k: v for k, v in r.items() if not k.startswith('_')} for r in rows]
    write_csv(f'{ROOT}/tables/tab_real_per_trial.csv', clean); summ = summarise(rows); write_csv(f'{ROOT}/tables/tab_real.csv', summ)
    write_csv(f'{ROOT}/tables/start_repeatability.csv', start_rep(rows)); write_csv(f'{ROOT}/tables/tab_resources.csv', resources(rows))
    lat, allt = latency(); write_csv(f'{ROOT}/tables/tab_onboard_latency.csv', lat)
    sim = sim_summary(); write_csv(f'{ROOT}/tables/tab_sim2real.csv', sim2real(rows, sim))
    figures(rows)
    fig, ax = plt.subplots(figsize=(W1, 2.2))
    for env, c in (('A', '#D55E00'), ('B', '#0072B2')):
        if env in allt: x = np.sort(allt[env]); ax.plot(x, np.arange(1, len(x) + 1) / len(x), color=c, label=f'AS-EMRA Env {env} (Pi 4, n={len(x)})')
    ax.axvline(1000, color='0.6', ls=':', lw=0.8); ax.set_xlabel('planning time per plan (ms)'); ax.set_ylabel('CDF'); ax.legend(frameon=False, fontsize=6); plt.tight_layout(); plt.savefig(f'{ROOT}/figs/latency_cdf.pdf'); plt.close()
    return rows, summ

if __name__ == '__main__':
    rows, summ = main()
    print('%-4s %-7s %3s %4s %4s | %8s %8s %8s %6s %5s %6s | %s' % ('env', 'planner', 'n', 'ok', 'cont', 'time s', 'length', 'minclr', 'recov', '|w|', 'jerk', 'routes'))
    for r in summ: print('%-4s %-7s %3d %4d %4d | %8.1f %8.2f %8.3f %6.2f %5.2f %6.2f | %s' % (r['env'], r['planner'], r['n_trials'], r['n_success'], r['n_contacts'], r['time_to_goal_s_mean'], r['exec_length_m_mean'], r['exec_clear_min_m_mean'], r['recoveries_mean'], r['mean_abs_omega_mean'], r['rms_ang_jerk_mean'], r['route_classes']))
