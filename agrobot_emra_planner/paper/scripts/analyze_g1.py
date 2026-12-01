#!/usr/bin/env python3
"""G1 -> tables/g1_per_run.csv, tab_main.csv, friedman.csv"""
import glob, json, math, os, sys
import numpy as np
from scipy import stats
sys.path.insert(0, os.path.dirname(__file__))
from metrics import EnvCtx, metrics, ROOT, CIRC_R
from tabutil import write_csv, group, vals, mean, std, pct

def wilson(k, n, z=1.96):
    if n == 0: return float('nan'), float('nan')
    p = k / n; d = 1 + z * z / n; c = p + z * z / (2 * n); h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return 100 * (c - h) / d, 100 * (c + h) / d

def load(raw='raw/G1', envs='AB'):
    rows = []
    for env in envs:
        ctx = EnvCtx(env)
        for f in sorted(glob.glob(f'{ROOT}/{raw}/{env}/*/q*_run*.json')):
            r = json.load(open(f)); base = dict(env=env, planner=r.get('variant') or r['planner'], query=r['query'], run=r['run'], success=bool(r['success']),
                                                 time_ms=r.get('time_total_ms'), source=r.get('source') or '', fallback_used=r.get('fallback_used'))
            if r['success'] and r.get('final_path'):
                m = metrics(ctx, r['final_path'])
                if m:
                    base.update(m)
                    if r.get('seed_path'):
                        ms = metrics(ctx, r['seed_path'])
                        if ms:
                            for k in ('length', 'f_B', 'f_V'):
                                base['seed_' + k] = ms[k]
                                if ms[k] > 1e-9: base['PI_' + k] = 100 * (ms[k] - m[k]) / ms[k]
            rows.append(base)
    return rows

MAIN = [('length', 'L'), ('f_B', 'fB'), ('kappa_max', 'kmax'), ('kappa_viol_pct', 'kviol'), ('clear_min', 'minclear'), ('centre_mean', 'centring'), ('f_V', 'fV')]
HIGHER_BETTER = {'clear_min'}
ORDER = ['NAVFN', 'SMAC2D', 'SMACH', 'THETA', 'ASEMRA', 'MRA', 'PSO', 'GWO', 'WOA', 'EMRA_RAND', 'SEED_ONLY']

def main(rows=None):
    rows = rows or load(); os.makedirs(f'{ROOT}/tables', exist_ok=True)
    write_csv(f'{ROOT}/tables/g1_per_run.csv', rows)
    out = []
    for env in 'AB':
        d_e = [r for r in rows if r['env'] == env]
        by = group(d_e, 'planner'); ase = [r for r in by.get(('ASEMRA',), []) if r['success']]
        for pl in [p for p in ORDER if (p,) in by]:
            g = by[(pl,)]; n = len(g); ok = [r for r in g if r['success']]; k = len(ok); lo, hi = wilson(k, n)
            row = dict(env=env, planner=pl, n=n, SR_pct=round(100 * k / n, 1), SR_ci_lo=round(lo, 1), SR_ci_hi=round(hi, 1))
            for col, short in MAIN:
                v = vals(ok, col); row[short + '_mean'] = mean(v); row[short + '_std'] = std(v); row[short + '_n'] = len(v)
                va = vals(ase, col)
                if pl != 'ASEMRA' and len(v) > 1 and len(va) > 1:
                    p = float(stats.ranksums(va, v).pvalue); row[short + '_p_vs_ASEMRA'] = p; row[short + '_sig'] = '†' if p < 0.05 else ''
            cm = vals(ok, 'clear_min'); row['unsafe_pct_clear<0.23'] = round(100 * float(np.mean(cm < CIRC_R)), 1) if len(cm) else float('nan')
            t = vals(g, 'time_ms'); row['time_med_ms'] = pct(t, 50); row['time_p95_ms'] = pct(t, 95)
            out.append(row)
    write_csv(f'{ROOT}/tables/tab_main.csv', out)
    fr = []
    for col in [c for c, _ in MAIN if c != 'centre_mean'] + ['time_ms']:
        cell = {}
        for (env, q, pl), g in group([r for r in rows if r['success']], 'env', 'query', 'planner').items():
            v = vals(g, col)
            if len(v): cell[(env, q, pl)] = float(v.mean())
        planners = [p for p in ORDER if all((e, q, p) in cell for e in 'AB' for q in ('q1', 'q2', 'q3'))]
        if len(planners) < 3: continue
        M = np.array([[cell[(e, q, p)] for p in planners] for e in 'AB' for q in ('q1', 'q2', 'q3')])
        if col in HIGHER_BETTER: M = -M
        ranks = np.apply_along_axis(stats.rankdata, 1, M); chi, p = stats.friedmanchisquare(*[M[:, j] for j in range(M.shape[1])])
        for j, pl in enumerate(planners): fr.append(dict(metric=col, planner=pl, mean_rank=round(float(ranks[:, j].mean()), 2), friedman_chi2=round(float(chi), 2), p=float(p), blocks=M.shape[0]))
    write_csv(f'{ROOT}/tables/friedman.csv', fr)
    return rows, out

if __name__ == '__main__':
    rows, tab = main()
    cols = ['env', 'planner', 'SR_pct', 'L_mean', 'fB_mean', 'kmax_mean', 'kviol_mean', 'minclear_mean', 'centring_mean', 'fV_mean', 'unsafe_pct_clear<0.23', 'time_med_ms']
    print(('%-4s %-10s' + ' %9s' * (len(cols) - 2)) % tuple(cols))
    for r in tab: print(('%-4s %-10s' + ' %9.3f' * (len(cols) - 2)) % tuple([r['env'], r['planner']] + [r[c] for c in cols[2:]]))
