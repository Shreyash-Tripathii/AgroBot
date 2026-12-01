#!/usr/bin/env python3
"""G6 -> tables/tab_gazebo_nav.csv, sim_q1_summary.csv, g6_per_trial.csv, figs/traj_sim_A/B.pdf, replan.pdf"""
import glob, json, math, os, sys
import numpy as np
from scipy import stats
from scipy.signal import savgol_filter
sys.path.insert(0, os.path.dirname(__file__))
from metrics import EnvCtx, ROOT, resample
from tabutil import write_csv, group, vals, mean, std
from plotstyle import plt, COL, lab, W1
from analyze_g1 import wilson

def frechet(P, Q):
    """discrete Frechet distance between two polylines (n x 2)"""
    n, m = len(P), len(Q); D = np.hypot(P[:, None, 0] - Q[None, :, 0], P[:, None, 1] - Q[None, :, 1]); ca = np.full((n, m), np.inf); ca[0, 0] = D[0, 0]
    for i in range(1, n): ca[i, 0] = max(ca[i - 1, 0], D[i, 0])
    for j in range(1, m): ca[0, j] = max(ca[0, j - 1], D[0, j])
    for i in range(1, n):
        for j in range(1, m): ca[i, j] = max(min(ca[i - 1, j], ca[i, j - 1], ca[i - 1, j - 1]), D[i, j])
    return float(ca[-1, -1])

def trial_metrics(ctx, d, res):
    gt = d['gt']; out = {}
    if len(gt) < 12: return out
    t = gt[:, 0]; xy = gt[:, 1:3]; yaw = np.unwrap(gt[:, 3]); dt = float(np.median(np.diff(t)))
    cl = ctx.clearance(xy[:, 0], xy[:, 1], cap=1.0)
    out['exec_clear_min'] = float(cl.min()); out['exec_clear_mean'] = float(cl.mean())
    sc = d['scan']
    out['scan_min_range'] = float(sc[:, 1].min()) if len(sc) else float('nan')
    # corridor centring: geometric (gt) and scan-based ((left - right) / 2 at +-90 deg)
    out['exec_centre_gt'] = out['exec_centre_scan'] = float('nan')
    for name, c_ in ctx.regions['corridors'].items():
        P = np.array(c_['polygon']); x0, x1, y0, y1 = P[0, 0], P[1, 0], P[0, 1], P[2, 1]; cx = c_['centre_line'][0][0]
        ins = (xy[:, 0] >= x0) & (xy[:, 0] <= x1) & (xy[:, 1] >= y0) & (xy[:, 1] <= y1)
        if ins.sum() >= 5 and xy[ins, 1].min() <= y0 + 0.2 * (y1 - y0) and xy[ins, 1].max() >= y1 - 0.2 * (y1 - y0):
            out['exec_centre_gt'] = float(np.abs(xy[ins, 0] - cx).mean())
            if len(sc):
                si = np.searchsorted(sc[:, 0], t[ins]).clip(0, len(sc) - 1); l, r = sc[si, 2], sc[si, 3]; ok = np.isfinite(l) & np.isfinite(r)
                if ok.any(): out['exec_centre_scan'] = float(np.abs((l[ok] - r[ok]) / 2).mean())
    cmd = d['cmd']; out['mean_abs_omega'] = float(np.abs(cmd[:, 2]).mean()) if len(cmd) else float('nan')
    # angular jerk from the ground-truth yaw: smooth with Savitzky-Golay, third derivative, RMS
    w = min(11, (len(yaw) // 2) * 2 - 1)
    if w >= 7:
        jerk = savgol_filter(yaw, w, 4, deriv=3, delta=dt); out['rms_ang_jerk'] = float(np.sqrt(np.mean(jerk ** 2)))
    # replan stability: Frechet distance between consecutive /plan messages, route switch = > 0.5 m
    pt, pn, pxy = d['plan_t'], d['plan_n'], d['plan_xy']; plans = []; o = 0
    for n in pn: plans.append(resample(pxy[o:o + n], 0.1)); o += n
    dfd = [frechet(plans[i], plans[i + 1]) for i in range(len(plans) - 1) if len(plans[i]) > 1 and len(plans[i + 1]) > 1]
    out['replan_dfd_mean'] = float(np.mean(dfd)) if dfd else float('nan'); out['replan_dfd_max'] = float(np.max(dfd)) if dfd else float('nan')
    out['route_switches'] = int(sum(x > 0.5 for x in dfd)); out['n_plans'] = len(plans)
    return out

def main():
    ctxs = {e: EnvCtx(e) for e in 'AB'}; rows = []
    for f in sorted(glob.glob(f'{ROOT}/raw/G6/*/*/q*_t*/result.json')):
        res = json.load(open(f)); d = np.load(os.path.join(os.path.dirname(f), 'track.npz'))
        row = dict(env=res['env'], planner=res['planner'], query=res['query'], trial=res['trial'], success=bool(res['success']), failure_reason=res['failure_reason'].split(':')[0],
                   time_to_goal_s=res['time_to_goal_s'], exec_length=res['executed_length_m'], recoveries=res['recoveries_count'], goal_err=res['goal_err_gt_m'],
                   min_gap_to_walls=res['min_gap_to_walls_m'], loc_err_max=res['loc_err_max_m'])
        row.update(trial_metrics(ctxs[res['env']], {k: d[k] for k in d.files}, res)); rows.append(row)
    if not rows: print('no G6 results yet'); return
    write_csv(f'{ROOT}/tables/g6_per_trial.csv', rows)
    cols = [('time_to_goal_s', 'time'), ('exec_length', 'length'), ('exec_clear_min', 'minclear'), ('exec_centre_gt', 'centre_gt'), ('exec_centre_scan', 'centre_scan'), ('mean_abs_omega', 'omega'),
            ('rms_ang_jerk', 'jerk'), ('recoveries', 'recov'), ('goal_err', 'goalerr'), ('replan_dfd_mean', 'dfd'), ('route_switches', 'switches')]
    def summarise(sel, keys):
        out = []
        for key, g in group(sel, *keys).items():
            ok = [r for r in g if r['success']]; k = len(ok); lo, hi = wilson(k, len(g))
            row = dict(zip(keys, key)); row.update(n=len(g), SR_pct=round(100 * k / len(g), 1), SR_ci_lo=round(lo, 1), SR_ci_hi=round(hi, 1))
            for c, nm in cols:
                v = vals(ok if nm not in ('recov', 'switches', 'dfd') else g, c); row[nm + '_mean'] = mean(v); row[nm + '_std'] = std(v)
            for reason in ('collision', 'timeout', 'recovery_loop', 'localization_lost', 'planner_fail', 'other'): row['n_' + reason] = sum(r['failure_reason'] == reason for r in g)
            out.append(row)
        return out
    order = ['NAVFN', 'SMAC2D', 'THETA', 'PSO', 'ASEMRA']
    by_env = summarise(rows, ['env', 'planner']); by_q = summarise(rows, ['env', 'query', 'planner'])
    key = lambda r: (r['env'], r.get('query', ''), order.index(r['planner']) if r['planner'] in order else 9)
    write_csv(f'{ROOT}/tables/tab_gazebo_nav.csv', sorted(by_env, key=key)); write_csv(f'{ROOT}/tables/tab_gazebo_nav_by_query.csv', sorted(by_q, key=key))
    # Wilcoxon AS-EMRA vs each baseline (per env, pooled over queries) for time and length
    sig = []
    for env in 'AB':
        a = [r for r in rows if r['env'] == env and r['planner'] == 'ASEMRA' and r['success']]
        for pl in order:
            if pl == 'ASEMRA': continue
            b = [r for r in rows if r['env'] == env and r['planner'] == pl and r['success']]
            row = dict(env=env, baseline=pl)
            for c in ('time_to_goal_s', 'exec_length', 'exec_clear_min', 'rms_ang_jerk'):
                x, y = vals(a, c), vals(b, c); row['p_' + c] = float(stats.ranksums(x, y).pvalue) if len(x) > 1 and len(y) > 1 else float('nan')
            sig.append(row)
    write_csv(f'{ROOT}/tables/tab_gazebo_nav_wilcoxon.csv', sig)
    q1 = [r for r in by_q if r['query'] == 'q1' and r['planner'] in ('NAVFN', 'ASEMRA')]
    write_csv(f'{ROOT}/tables/sim_q1_summary.csv', sorted(q1, key=key))
    # figures
    for env in 'AB':
        ctx = ctxs[env]; fig, axs = plt.subplots(1, 2, figsize=(7.16, 2.7))
        for ax, pls in zip(axs, (('NAVFN', 'ASEMRA'), ('SMAC2D', 'THETA', 'PSO'))):
            ax.imshow(np.where(ctx.occ, 0.0, 0.93), cmap='gray', vmin=0, vmax=1, origin='lower', extent=[ctx.ox, ctx.ox + ctx.occ.shape[1] * ctx.res, ctx.oy, ctx.oy + ctx.occ.shape[0] * ctx.res])
            for pl in pls:
                for i, f in enumerate(sorted(glob.glob(f'{ROOT}/raw/G6/{env}/{pl}/q1_t*/track.npz'))):
                    g = np.load(f)['gt']
                    if len(g): ax.plot(g[:, 1], g[:, 2], color=COL[pl], lw=0.6, alpha=0.55, label=lab(pl) if i == 0 else None)
            Q = ctx.queries['q1']; ax.plot(*Q['start'][:2], 'o', color='#009E73', ms=5, mec='k', zorder=6); ax.plot(*Q['goal'][:2], 's', color='#D55E00', ms=5, mec='k', zorder=6)
            ax.set_aspect('equal'); ax.legend(frameon=False, fontsize=6, loc='lower left'); ax.set_title(f'Env {env} q1: executed trajectories (ground truth)'); ax.tick_params(labelsize=6)
        plt.tight_layout(); plt.savefig(f'{ROOT}/figs/traj_sim_{env}.pdf'); plt.close()
    fig, ax = plt.subplots(figsize=(W1, 2.2)); data = []; names = []
    for pl in order:
        v = [r['replan_dfd_mean'] for r in rows if r['planner'] == pl and r.get('replan_dfd_mean') == r.get('replan_dfd_mean')]
        if v: data.append(v); names.append(pl)
    if data:
        bp = ax.boxplot(data, vert=True, patch_artist=True, showfliers=True, flierprops=dict(markersize=2), medianprops=dict(color='k', lw=0.8))
        for patch, p in zip(bp['boxes'], names): patch.set_facecolor(COL[p]); patch.set_alpha(0.85)
        ax.set_xticklabels([lab(p) for p in names], rotation=30, ha='right'); ax.set_ylabel('mean Fréchet dist. between\nconsecutive plans (m)'); ax.set_yscale('symlog', linthresh=0.02)
    plt.tight_layout(); plt.savefig(f'{ROOT}/figs/replan.pdf'); plt.close()
    print('G6 trials analysed:', len(rows)); return by_env

if __name__ == '__main__':
    by_env = main()
    if by_env:
        print('%-3s %-7s %4s %6s %7s %8s %8s %6s %6s %6s' % ('env', 'planner', 'n', 'SR%', 'time', 'length', 'minclr', 'rec', 'coll', 'tmo'))
        for r in by_env: print('%-3s %-7s %4d %6.1f %7.1f %8.2f %8.3f %6.2f %6d %6d' % (r['env'], r['planner'], r['n'], r['SR_pct'], r['time_mean'], r['length_mean'], r['minclear_mean'], r['recov_mean'], r['n_collision'], r['n_timeout']))
