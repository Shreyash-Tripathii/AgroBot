#!/usr/bin/env python3
"""G2 convergence, G3 anytime, G4 ablation, G5 sensitivity, cost-term table -> tables/, figs/"""
import glob, json, math, os, sys
import numpy as np
from scipy import stats
sys.path.insert(0, os.path.dirname(__file__))
from metrics import EnvCtx, metrics, ROOT
from tabutil import write_csv, group, vals, mean, std, pct
from plotstyle import plt, COL, lab, W1

CTX = {e: EnvCtx(e) for e in 'AB'}
def load_dir(raw, env=None):
    rows = []
    for f in sorted(glob.glob(f'{ROOT}/{raw}/{env or "*"}/*/q*_run*.json')):
        r = json.load(open(f)); e = r['env']
        row = dict(env=e, variant=r.get('variant') or r['planner'], query=r['query'], run=r['run'], success=bool(r['success']), time_ms=r.get('time_total_ms'),
                   source=r.get('source') or '', J=(r.get('cost_terms_final') or {}).get('total'), iters=r.get('iterations'), t_max=r.get('t_max'))
        if r['success'] and r.get('final_path'):
            m = metrics(CTX[e], r['final_path']);
            if m: row.update(m)
        rows.append(row)
    return rows

# ---------- G4 ablation ----------
def g4():
    rows = load_dir('raw/G4', 'B'); full = [r for r in rows if r['variant'] == 'full' and r['success']]; out = []
    for v, g in group(rows, 'variant').items():
        ok = [r for r in g if r['success']]; row = dict(variant=v[0], n=len(g), SR_pct=round(100 * len(ok) / len(g), 1))
        for col, nm in (('length', 'L'), ('f_B', 'fB'), ('kappa_max', 'kmax'), ('kappa_viol_pct', 'kviol'), ('clear_min', 'minclear'), ('f_V', 'fV'), ('centre_mean', 'centring'), ('J', 'J_total')):
            x = vals(ok, col); row[nm + '_mean'] = mean(x); row[nm + '_std'] = std(x)
            xf = vals(full, col)
            if v[0] != 'full' and len(x) > 1 and len(xf) > 1: row[nm + '_sig'] = '†' if stats.ranksums(xf, x).pvalue < 0.05 else ''
        row['time_med_ms'] = pct(vals(g, 'time_ms'), 50)
        src = {}
        for r in ok: src[r['source']] = src.get(r['source'], 0) + 1
        row['emra_leader_used_pct'] = round(100 * src.get('emra', 0) / max(1, len(ok)), 1)
        out.append(row)
    order = ['full', 'no_seed', 'no_fallback', 'mra_K', 'no_noise', 'inflation_cost', 'plain_astar_seed', 'no_bend', 'no_curv', 'no_voronoi', 'no_voronoi_all']
    out.sort(key=lambda r: order.index(r['variant']) if r['variant'] in order else 99)
    write_csv(f'{ROOT}/tables/tab_ablation.csv', out); return out

# ---------- cost terms seed vs final (G1, AS-EMRA) ----------
def terms():
    out = []
    for env in 'AB':
        T = {'seed': [], 'final': []}
        for f in glob.glob(f'{ROOT}/raw/G1/{env}/ASEMRA/q*_run*.json'):
            r = json.load(open(f))
            if r['success'] and r.get('cost_terms_seed') and r.get('cost_terms_final'):
                T['seed'].append(r['cost_terms_seed']); T['final'].append(r['cost_terms_final'])
        for term in ('length', 'voronoi', 'bending', 'curvature', 'clearance', 'cost', 'collision', 'total'):
            s = np.array([t[term] for t in T['seed']]); fi = np.array([t[term] for t in T['final']])
            out.append(dict(env=env, term=term, seed_mean=float(s.mean()), final_mean=float(fi.mean()), change_pct=float(100 * (fi.mean() - s.mean()) / s.mean()) if s.mean() > 1e-9 else float('nan'), n=len(s)))
    write_csv(f'{ROOT}/tables/tab_terms.csv', out); return out

# ---------- G2 convergence ----------
def convergence():
    fig, axs = plt.subplots(1, 2, figsize=(2 * W1, 2.2), sharey=True)
    for ax, env in zip(axs, 'AB'):
        for pl in ('ASEMRA', 'MRA', 'PSO', 'GWO', 'WOA'):
            curves = []
            for f in glob.glob(f'{ROOT}/raw/G1/{env}/{pl}/q*_run*.json'):
                r = json.load(open(f)); h = r.get('best_fitness_history'); tm = r.get('t_max')
                if not h or not tm or len(h) < 3 or h[0] <= 1e-9: continue
                h = np.array(h); tau = np.arange(len(h)) / tm; grid = np.linspace(0, 1, 101)
                curves.append(np.interp(grid, tau, h / h[0], right=h[-1] / h[0]))
            if curves:
                C = np.array(curves); ax.plot(grid, np.median(C, 0), color=COL[pl], lw=1.6 if pl == 'ASEMRA' else 1.0, label=lab(pl))
        for x in (0.3, 0.7): ax.axvline(x, color='0.6', ls=':', lw=0.8)
        ax.set_title(f'Env {env}'); ax.set_xlabel(r'$\tau = t/T_{max}$'); ax.set_xlim(0, 1)
    axs[0].set_ylabel('best cost / initial cost (median)'); axs[0].legend(frameon=False)
    plt.tight_layout(); plt.savefig(f'{ROOT}/figs/convergence.pdf'); plt.close()

# ---------- G3 anytime ----------
def anytime():
    rows = load_dir('raw/G3'); out = []
    for (env, v), g in sorted(group(rows, 'env', 'variant').items(), key=lambda kv: (kv[0][0], int(kv[0][1][1:]))):
        ok = [r for r in g if r['success']]
        out.append(dict(env=env, budget_ms=int(v[1:]), n=len(g), SR_pct=round(100 * len(ok) / len(g), 1), J_median=pct(vals(ok, 'J'), 50), J_q25=pct(vals(ok, 'J'), 25), J_q75=pct(vals(ok, 'J'),75),
                        fB_median=pct(vals(ok, 'f_B'), 50), fV_median=pct(vals(ok, 'f_V'), 50), L_median=pct(vals(ok, 'length'), 50),
                        time_med_ms=pct(vals(g, 'time_ms'), 50), time_p95_ms=pct(vals(g, 'time_ms'), 95), iters_median=pct(vals(ok, 'iters'), 50)))
    write_csv(f'{ROOT}/tables/anytime_desktop.csv', out); write_csv(f'{ROOT}/figs/anytime_desktop.csv', out)
    fig, axs = plt.subplots(1, 2, figsize=(2 * W1, 2.2))
    for env, c in (('A', '#D55E00'), ('B', '#0072B2')):
        o = [r for r in out if r['env'] == env]; b = [r['budget_ms'] for r in o]
        axs[0].plot(b, [r['J_median'] for r in o], 'o-', color=c, ms=3, label=f'Env {env} q1'); axs[0].fill_between(b, [r['J_q25'] for r in o], [r['J_q75'] for r in o], color=c, alpha=0.15)
        axs[1].plot(b, [r['fB_median'] for r in o], 'o-', color=c, ms=3, label=f'Env {env} q1')
    for ax, yl in zip(axs, ('objective J (median, IQR)', r'bending energy $f_B$ (median)')):
        ax.set_xscale('log'); ax.set_xlabel('time budget (ms)'); ax.set_ylabel(yl)
    axs[0].legend(frameon=False); plt.tight_layout(); plt.savefig(f'{ROOT}/figs/anytime.pdf'); plt.close(); return out

# ---------- G5 sensitivity ----------
def sensitivity():
    rows = load_dir('raw/G5'); out = []
    for (env, v), g in group(rows, 'env', 'variant').items():
        ok = [r for r in g if r['success']]
        out.append(dict(env=env, variant=v, n=len(g), SR_pct=round(100 * len(ok) / len(g), 1), J_median=pct(vals(ok, 'J'), 50), fB_median=pct(vals(ok, 'f_B'), 50), fV_median=pct(vals(ok, 'f_V'), 50),
                        L_median=pct(vals(ok, 'length'), 50), kmax_median=pct(vals(ok, 'kappa_max'), 50), kviol_median=pct(vals(ok, 'kappa_viol_pct'), 50), minclear_median=pct(vals(ok, 'clear_min'), 50),
                        centring_median=pct(vals(ok, 'centre_mean'), 50), time_med_ms=pct(vals(g, 'time_ms'), 50)))
    write_csv(f'{ROOT}/tables/tab_sensitivity.csv', out)
    B = {r['variant']: r for r in out if r['env'] == 'B'}
    ns, ms = (10, 20, 30, 50), (5, 10, 15, 20)
    fig, axs = plt.subplots(1, 3, figsize=(2 * W1, 2.0))
    for ax, key, title in zip(axs[:2], ('J_median', 'time_med_ms'), ('objective J (median)', 'time (ms, median)')):
        M = np.array([[B[f'n{n}_m{m}'][key] for m in ms] for n in ns]); im = ax.imshow(M, cmap='viridis_r' if key == 'J_median' else 'viridis', aspect='auto', interpolation='nearest')
        ax.set_xticks(range(4)); ax.set_xticklabels(ms); ax.set_yticks(range(4)); ax.set_yticklabels(ns); ax.set_xlabel('control points m'); ax.set_ylabel('population n'); ax.set_title(title)
        for i in range(4):
            for j in range(4): ax.text(j, i, f'{M[i, j]:.3g}', ha='center', va='center', fontsize=6, color='w')
    sweeps = (('wvor', 'w_voronoi'), ('wbend', 'w_bend'), ('alpha', 'alpha'), ('rmin', 'r_min'))
    for name, xl in sweeps:
        xs = sorted((float(v.split('_')[1]), v) for v in B if v.startswith(name + '_')); axs[2].plot([x for x, _ in xs], [B[v]['fB_median'] / max(1e-9, B['n30_m15']['fB_median']) for _, v in xs], 'o-', ms=3, label=xl)
    axs[2].set_xscale('symlog', linthresh=0.1); axs[2].set_xlabel('parameter value'); axs[2].set_ylabel(r'$f_B$ / reference'); axs[2].legend(frameon=False, fontsize=6)
    plt.tight_layout(); plt.savefig(f'{ROOT}/figs/sensitivity.pdf'); plt.close()
    fig, axs = plt.subplots(1, 3, figsize=(2 * W1, 2.0))
    for env, q, c in (('B', 'q1', '#0072B2'), ('A', 'q2', '#D55E00')):
        xs = sorted((float(v.split('_')[1]), v) for (e, v) in group(rows, 'env', 'variant') if False) if False else sorted((float(r['variant'].split('_')[1]), r) for r in out if r['env'] == env and r['variant'].startswith('dmax_'))
        x = [a for a, _ in xs]
        for ax, key in zip(axs, ('fV_median', 'minclear_median', 'L_median')): ax.plot(x, [r[key] for _, r in xs], 'o-', color=c, ms=3, label=f'Env {env} {q}')
    for ax, yl in zip(axs, (r'$f_V$', 'min clearance (m)', 'length (m)')): ax.set_xlabel(r'$d_{max}$ (m)'); ax.set_ylabel(yl)
    axs[0].legend(frameon=False); plt.tight_layout(); plt.savefig(f'{ROOT}/figs/dmax_sweep.pdf'); plt.close()
    return out

if __name__ == '__main__':
    os.makedirs(f'{ROOT}/figs', exist_ok=True); os.makedirs(f'{ROOT}/tables', exist_ok=True)
    what = sys.argv[1:] or ['g4', 'terms', 'conv', 'g3', 'g5']
    if 'g4' in what:
        print('G4 ablation (Env B, q1-q3, 30 seeds):'); o = g4()
        print('%-17s %5s %7s %7s %7s %8s %8s %7s %7s %7s' % ('variant', 'SR%', 'L', 'fB', 'kmax', 'kviol%', 'minclr', 'fV', 'J', 'ms'))
        for r in o: print('%-17s %5.1f %7.3f %7.3f %7.3f %8.3f %8.3f %7.3f %7.3f %7.1f' % (r['variant'], r['SR_pct'], r['L_mean'], r['fB_mean'], r['kmax_mean'], r['kviol_mean'], r['minclear_mean'], r['fV_mean'], r['J_total_mean'], r['time_med_ms']))
    if 'terms' in what:
        print('\nseed vs final cost terms (AS-EMRA, G1):')
        for r in terms(): print(r['env'], '%-10s seed %8.3f final %8.3f (%+.1f%%)' % (r['term'], r['seed_mean'], r['final_mean'], r['change_pct']))
    if 'conv' in what: convergence(); print('\nconvergence.pdf written')
    if 'g3' in what:
        print('\nG3 anytime:')
        for r in anytime(): print(r['env'], '%5d ms  SR %5.1f  J %.3f  fB %.3f  actual median %.1f ms  iters %.0f' % (r['budget_ms'], r['SR_pct'], r['J_median'], r['fB_median'], r['time_med_ms'], r['iters_median']))
    if 'g5' in what: sensitivity(); print('\nsensitivity.pdf, dmax_sweep.pdf written')
