#!/usr/bin/env python3
"""Pi 4 onboard benchmark -> tables/tab_onboard_latency.csv, figs/anytime_onboard.csv, figs/latency_cdf.pdf, figs/anytime_desktop_vs_onboard.pdf"""
import csv, glob, json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from tabutil import write_csv, pct
from plotstyle import plt, COL, lab, W1
ROOT = os.path.expanduser('~/emra_results')
def load(pat):
    out = []
    for f in sorted(glob.glob(pat)):
        r = json.load(open(f)); out.append(r)
    return out
def col(rs, k, sub=None):
    v = []
    for r in rs:
        x = r.get(k) if sub is None else (r.get(k) or {}).get(sub)
        if x is not None and r.get('success'): v.append(x)
    return np.array(v, float)
desk = {(r['env'], r['planner']): float(r['time_med_ms']) for r in csv.DictReader(open(f'{ROOT}/tables/tab_main.csv'))}
rows = []; cdf = {}
for env in 'AB':
    for pl in ('NAVFN', 'ASEMRA'):
        rs = load(f'{ROOT}/raw/R0_latency/{env}/{pl}/q1_run*.json'); t = col(rs, 'time_total_ms'); cdf[(env, pl)] = np.sort(t)
        row = dict(env=env, planner=pl, setting='default', source='Pi 4 benchmark, headless planner server on map_real, robot stationary', n_calls=len(rs), n_success=int(sum(bool(r['success']) for r in rs)),
                   median_ms=np.median(t), p95_ms=np.percentile(t, 95), max_ms=t.max(), mean_ms=t.mean(), std_ms=t.std(ddof=1), desktop_median_ms=desk[(env, pl)], pi_vs_desktop_x=np.median(t) / desk[(env, pl)])
        if pl == 'ASEMRA':
            for k, nm in (('time_astar_ms', 'median_astar_ms'), ('time_voronoi_ms', 'median_voronoi_ms'), ('time_opt_ms', 'median_opt_ms'), ('time_snapshot_edt_ms', 'median_snapshot_edt_ms'), ('iterations', 'median_iterations')): row[nm] = np.median(col(rs, k))
        rows.append(row)
live = []
for f in glob.glob(f'{ROOT}/raw/R1/*/ASEMRA/q1_t*/plugin/*.json'):
    r = json.load(open(f))
    if r.get('success') and r.get('time_total_ms'): live.append(r['time_total_ms'])
live = np.array(live); rows.append(dict(env='both', planner='ASEMRA', setting='default (live trials)', source='plugin logs during the 10 real AS-EMRA trials (1 Hz replans, robot driving, Nav2 + lidar running)', n_calls=len(live),
                                       n_success=len(live), median_ms=np.median(live), p95_ms=np.percentile(live, 95), max_ms=live.max(), mean_ms=live.mean(), std_ms=live.std(ddof=1)))
# anytime (budget sweep)
any_rows = []; budgets = (10, 25, 50, 100, 200, 500, 1000)
for env in 'AB':
    for b in budgets:
        rs = load(f'{ROOT}/raw/G3_onboard/{env}/b{b}/q1_run*.json'); t = col(rs, 'time_total_ms'); J = col(rs, 'cost_terms_final', 'total'); bend = col(rs, 'cost_terms_final', 'bending'); it = col(rs, 'iterations')
        any_rows.append(dict(env=env, budget_ms=b, n=len(rs), SR_pct=100 * sum(bool(r['success']) for r in rs) / len(rs), J_median=np.median(J), J_q25=np.percentile(J, 25), J_q75=np.percentile(J, 75), bending_median=np.median(bend),
                             time_med_ms=np.median(t), time_p95_ms=np.percentile(t, 95), time_max_ms=t.max(), iters_median=np.median(it), overrun_vs_budget_pct=100 * (np.median(t) - b) / b))
        rows.append(dict(env=env, planner='ASEMRA', setting=f'time_budget_ms={b}', source='Pi 4 benchmark', n_calls=len(rs), n_success=int(sum(bool(r['success']) for r in rs)), median_ms=np.median(t), p95_ms=np.percentile(t, 95), max_ms=t.max(), mean_ms=t.mean(), std_ms=t.std(ddof=1)))
write_csv(f'{ROOT}/tables/tab_onboard_latency.csv', rows); write_csv(f'{ROOT}/figs/anytime_onboard.csv', any_rows); write_csv(f'{ROOT}/tables/anytime_onboard.csv', any_rows)
# figures
fig, ax = plt.subplots(figsize=(W1, 2.3))
for (env, pl), x in cdf.items(): ax.plot(x, np.arange(1, len(x) + 1) / len(x), color=COL[pl], ls='-' if env == 'A' else '--', lw=1.4, label=f'{lab(pl)} Env {env}')
x = np.sort(live); ax.plot(x, np.arange(1, len(x) + 1) / len(x), color='0.5', lw=1.0, ls=':', label='AS-EMRA live trials')
ax.set_xscale('log'); ax.axvline(1000, color='0.7', lw=0.7, ls=':'); ax.set_xlabel('planning time on the Pi 4 (ms)'); ax.set_ylabel('CDF'); ax.legend(frameon=False, fontsize=6, loc='lower right'); plt.tight_layout(); plt.savefig(f'{ROOT}/figs/latency_cdf.pdf'); plt.close()
dk = {(r['env'], int(r['budget_ms'])): r for r in csv.DictReader(open(f'{ROOT}/tables/anytime_desktop.csv'))}
fig, axs = plt.subplots(1, 2, figsize=(2 * W1, 2.2))
for ax, env in zip(axs, 'AB'):
    o = [r for r in any_rows if r['env'] == env]; ax.plot([r['budget_ms'] for r in o], [r['J_median'] for r in o], 'o-', color='#D55E00', ms=3, label='Pi 4')
    ax.fill_between([r['budget_ms'] for r in o], [r['J_q25'] for r in o], [r['J_q75'] for r in o], color='#D55E00', alpha=0.15)
    ax.plot(budgets, [float(dk[(env, b)]['J_median']) for b in budgets], 's--', color='#0072B2', ms=3, label='desktop'); ax.set_xscale('log'); ax.set_xlabel('time budget (ms)'); ax.set_ylabel('objective J (median)'); ax.set_title(f'Env {env} q1'); ax.legend(frameon=False)
plt.tight_layout(); plt.savefig(f'{ROOT}/figs/anytime_desktop_vs_onboard.pdf'); plt.close()
print('%-3s %-7s %-22s %4s %4s | %8s %8s %8s | %8s %6s' % ('env', 'planner', 'setting', 'n', 'ok', 'median', 'p95', 'max', 'desktop', 'x'))
for r in rows:
    if r['setting'].startswith('default'): print('%-3s %-7s %-22s %4d %4d | %8.1f %8.1f %8.1f | %8s %6s' % (r['env'], r['planner'], r['setting'], r['n_calls'], r['n_success'], r['median_ms'], r['p95_ms'], r['max_ms'], '%.1f' % r['desktop_median_ms'] if 'desktop_median_ms' in r else '-', '%.1f' % r['pi_vs_desktop_x'] if 'pi_vs_desktop_x' in r else '-'))
print('\nbudget sweep on the Pi (ASEMRA q1):'); print('%-3s %6s %5s | %8s %8s %8s | %8s %7s | %5s' % ('env', 'budget', 'SR%', 'median', 'p95', 'max', 'J med', 'iters', 'over%'))
for r in any_rows: print('%-3s %6d %5.0f | %8.1f %8.1f %8.1f | %8.3f %7.0f | %+5.0f' % (r['env'], r['budget_ms'], r['SR_pct'], r['time_med_ms'], r['time_p95_ms'], r['time_max_ms'], r['J_median'], r['iters_median'], r['overrun_vs_budget_pct']))
