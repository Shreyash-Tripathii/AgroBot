#!/usr/bin/env python3
"""Turn the finished runs into the hand-back package of Section 6.

  analyze.py [--out RESULTS_ROOT] [--package DIR] [--no-zip]
Blocks that have no runs yet are skipped (and listed in SUMMARY.md). Needs only numpy / scipy / matplotlib / yaml.
"""
import argparse
import csv
import glob
import json
import math
import os
import shutil
import sys
import time
import zipfile
from collections import OrderedDict, defaultdict

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from lib import geom, metrics, runner, stats          # noqa: E402

import matplotlib          # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt          # noqa: E402
from matplotlib.patches import Rectangle          # noqa: E402

# Okabe-Ito, safe for colour-blind readers; every method keeps its colour in every figure
COLOR = {'EMRA_L': '#0072B2', 'AMCL_G': '#E69F00', 'AMCL_GS': '#D55E00', 'AMCL_K': '#E69F00', 'EMRA_C': '#0072B2', 'DWB': '#E69F00',
         'MPPI': '#009E73', 'RPP': '#CC79A7', 'EMRA_S': '#0072B2', 'NONE': '#000000', 'SIMPLE': '#E69F00', 'SG': '#009E73',
         'CONSTR': '#CC79A7', 'EMRA_FULL': '#0072B2', 'DEFAULT': '#E69F00', 'NAV2_STRONG': '#009E73', 'ONLY_L': '#56B4E9'}
STYLE = {'EMRA_L': '-', 'AMCL_G': '--', 'AMCL_GS': '-.', 'DEFAULT': '--', 'ONLY_L': '-'}
plt.rcParams.update({'font.size': 7, 'axes.linewidth': 0.6, 'legend.fontsize': 6, 'lines.linewidth': 1.0, 'pdf.fonttype': 42})
W = 3.5


# ---------------------------------------------------------------- io
def results(root, block):
    out = []
    for f in sorted(glob.glob(os.path.join(root, block, 'runs', '*', 'result.json'))):
        d = json.load(open(f))
        if d.get('status') == 'done' and '.aborted' not in f and '.partial' not in f:
            d['_dir'] = os.path.dirname(f)
            out.append(d)
    return out


def read_csv(path):
    if not os.path.isfile(path):
        return []
    return list(csv.DictReader(open(path)))


def table(path):
    """numeric CSV -> dict of float arrays (empty -> NaN)."""
    rows = read_csv(path)
    if not rows:
        return {}
    return {k: np.array([float(r[k]) if r[k] not in ('', None) else np.nan for r in rows]) for k in rows[0]}


def write_csv(path, rows):
    if not rows:
        return
    keys = list(OrderedDict((k, 1) for r in rows for k in r))
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        for r in rows:
            w.writerow({k: ('' if r.get(k) is None else (f'{r[k]:.6g}' if isinstance(r[k], float) else r[k])) for k in keys})


def num(v):
    if v is None or v == '':
        return None
    if isinstance(v, bool):
        return float(v)
    v = float(v)
    return v if math.isfinite(v) else None


def aggregate(rows, keys, metrics_all, quality=(), success='success', rates=()):
    """One table row per key tuple. `quality` metrics are summarised over successful runs only (n says how many);
    `rates` are boolean columns reported as a share with a Wilson 95 % interval."""
    groups = OrderedDict()
    for r in rows:
        groups.setdefault(tuple(r[k] for k in keys), []).append(r)
        if 'env' in keys:
            groups.setdefault(tuple('all' if k == 'env' else r[k] for k in keys), []).append(r)
    out = []
    for key, rs in sorted(groups.items(), key=lambda kv: tuple(map(str, kv[0]))):
        row = OrderedDict(zip(keys, key))
        row['n'] = len(rs)
        if success:
            k = sum(bool(r.get(success)) for r in rs)
            lo, hi = stats.wilson(k, len(rs))
            row.update(success_rate=k / len(rs), success_ci_lo=lo, success_ci_hi=hi, n_success=k)
        for name, col in rates:
            vals = [r[col] for r in rs if r.get(col) is not None]
            if vals:
                k = sum(bool(v) for v in vals)
                lo, hi = stats.wilson(k, len(vals))
                row.update({f'{name}_pct': 100.0 * k / len(vals), f'{name}_ci_lo_pct': 100 * lo, f'{name}_ci_hi_pct': 100 * hi})
        for m in list(metrics_all) + list(quality):
            sel = [r for r in rs if (m not in quality or not success or r.get(success))]
            s = stats.summary([num(r.get(m)) for r in sel])
            row.update({f'{m}_mean': s['mean'], f'{m}_std': s['std'], f'{m}_median': s['median'], f'{m}_iqr': s['iqr'], f'{m}_n': s['n']})
        out.append(row)
    return out


def blocks_by(rows, block_keys, cond_key, metric, only_success=False):
    out = defaultdict(dict)
    for r in rows:
        if only_success and not r.get('success'):
            continue
        v = num(r.get(metric))
        if v is not None:
            out[tuple(r[k] for k in block_keys)][r[cond_key]] = v
    return out


def run_tests(rows, block_keys, cond_key, ref, metrics_, success='success', only_success=(), paired=True, tag=''):
    conds = sorted({r[cond_key] for r in rows})
    out = []
    if ref not in conds or len(conds) < 2:
        return out
    if success:
        b = defaultdict(dict)
        for r in rows:
            b[tuple(r[k] for k in block_keys)][r[cond_key]] = bool(r.get(success))
        out += stats.success_tests(b, conds, ref, success, paired)
    for m in metrics_:
        out += stats.paired_tests(blocks_by(rows, block_keys, cond_key, m, m in only_success), conds, ref, m)
    for o in out:
        o['subset'] = tag
    return out


# ---------------------------------------------------------------- per block
class Package:
    def __init__(self, root, dst):
        self.root, self.dst = root, dst
        self.notes, self.headline = [], []
        for d in ('tables', 'per_run', 'stats', 'figs', 'configs', 'scripts'):
            os.makedirs(os.path.join(dst, d), exist_ok=True)

    def out(self, kind, name, rows):
        write_csv(os.path.join(self.dst, kind, name + ('_tests' if kind == 'stats' else '') + '.csv'), rows)

    def fig(self, fig, name, data):
        fig.tight_layout(pad=0.3)
        fig.savefig(os.path.join(self.dst, 'figs', f'{name}.pdf'))
        plt.close(fig)
        write_csv(os.path.join(self.dst, 'figs', f'{name}.csv'), data)

    def missing(self, what):
        self.notes.append(f'- {what}: no finished runs, skipped')

    def say(self, block, table_rows, keys, cols):
        self.headline.append(f'\n### {block}\n')
        self.headline.append('| ' + ' | '.join(keys + [c[0] for c in cols]) + ' |')
        self.headline.append('|' + '---|' * (len(keys) + len(cols)))
        for r in table_rows:
            if r.get('env', 'all') != 'all':
                continue
            vals = []
            for _, k in cols:
                v = r.get(k)
                vals.append('-' if v is None else (f'{v:.3g}' if isinstance(v, float) else str(v)))
            self.headline.append('| ' + ' | '.join([str(r[k]) for k in keys] + vals) + ' |')

    # -------------------------------- localization
    def loc_rows(self, res):
        rows = []
        for d in res:
            for method, m in d.get('methods', {}).items():
                rows.append(dict(run=d['id'], env=d['env'], world=d['world'], condition=d['world'], method=method, pose_id=d['rep'],
                                 x=d['pose'][0], y=d['pose'][1], yaw=d['pose'][2], **m))
        return rows

    LOC_M = ('err_xy_m', 'err_yaw_deg', 'travel_m', 'travel_rot_deg', 'cpu_pct')
    LOC_Q = ('t_first_correct_s', 't_declared_s')
    LOC_R = (('success25', 'success_25_10'), ('false_confident', 'false_confident'))

    def l1(self):
        res = results(self.root, 'L1')
        bank = []
        for env in 'AB':
            for r in read_csv(os.path.join(self.root, 'L1b_eval', f'{env}.csv')):
                acc, exy, eth = r['accepted'] == '1', float(r['err_xy_m']), float(r['err_yaw_deg'])
                ok = acc and exy < 0.10 and eth < 5
                ok25 = acc and exy < 0.25 and eth < 10
                bank.append(dict(run=f'{r["scan"]}_s{r["seed"]}', scan=r['scan'], seed=int(r['seed']), env=env, method='EMRA_L_bank',
                                 success_10_5=ok, success_25_10=ok25, false_confident=acc and not ok25, accepted=acc,
                                 t_declared_s=float(r['time_ms']) / 1e3 if acc else None,
                                 t_first_correct_s=float(r['time_ms']) / 1e3 if ok else None,
                                 err_xy_m=exy if acc else None, err_yaw_deg=eth if acc else None))
        if not res:
            self.missing('L1')
        rows = self.loc_rows(res)
        if not rows and not bank:
            return
        tab = aggregate(rows + bank, ['env', 'method'], self.LOC_M, self.LOC_Q, 'success_10_5', self.LOC_R)
        self.out('tables', 'tab_loc_global', tab)
        self.out('per_run', 'tab_loc_global', rows + bank)
        tests = []
        for env in ('A', 'B', 'all'):
            sub = [r for r in rows if env in ('all', r['env'])]
            tests += run_tests(sub, ['env', 'pose_id'], 'method', 'EMRA_L', ('t_first_correct_s', 'err_xy_m', 'err_yaw_deg'),
                               'success_10_5', paired=True, tag=env)
        self.out('stats', 'tab_loc_global', tests)
        self.say('L1 global localization (success = within 0.10 m / 5 deg)', tab, ['method'],
                 [('n', 'n'), ('success', 'success_rate'), ('false conf. %', 'false_confident_pct'), ('t first correct s (median)', 't_first_correct_s_median'),
                  ('err m (median)', 'err_xy_m_median')])
        if rows:
            self.fig_conv(res)
            self.agreement(res, bank)

    def agreement(self, res, bank):
        """Offline (same code, same scan, seed 1) against the first search of the live node on the L1 poses."""
        live = {d['id'].rsplit('_EMRA_L', 1)[0]: d['methods']['EMRA_L'] for d in res if d['condition'] == 'EMRA_L'}
        rows = []
        for b in bank:
            key = b['scan'].rsplit('_EMRA_L', 1)[0]
            if b['seed'] == 1 and b['scan'].endswith('_EMRA_L') and key in live:
                m = live[key]
                rows.append(dict(pose=key, live_success=m['success_10_5'], offline_success=b['success_10_5'],
                                 live_err_xy_m=m['err_xy_m'], offline_err_xy_m=b['err_xy_m'], live_search_ms=m.get('search_ms_first'),
                                 offline_ms=(b['t_declared_s'] or 0) * 1e3 or None))
        if rows:
            self.out('per_run', 'loc_offline_vs_live', rows)
            same = sum(r['live_success'] == r['offline_success'] for r in rows)
            self.headline.append(f'\nOffline vs live on the L1 poses: same success verdict on {same}/{len(rows)} poses.')

    def fig_conv(self, res):
        fig, axes = plt.subplots(1, 2, figsize=(W, 1.6), sharey=True)
        data = []
        for ax, env in zip(axes, 'AB'):
            for method, cap in (('EMRA_L', 10.0), ('AMCL_G', 10.0), ('AMCL_GS', 35.0)):
                ms = [d['methods'][method] for d in res if d['env'] == env and method in d['methods']]
                if not ms:
                    continue
                t = np.linspace(0, cap, int(cap * 10) + 1)
                share = np.array([np.mean([m['t_first_correct_s'] is not None and m['t_first_correct_s'] <= x for m in ms]) for x in t])
                ax.plot(t, share, STYLE.get(method, '-'), color=COLOR[method], label=method.replace('_', ' '))
                data += [dict(env=env, method=method, t_s=float(a), share_localized=float(b)) for a, b in zip(t, share)]
            ax.set_title(f'Env {env}')
            ax.set_xlabel('time (s)')
            ax.set_ylim(0, 1.02)
        axes[0].set_ylabel('share of runs localized')
        axes[1].legend(frameon=False)
        self.fig(fig, 'loc_conv', data)

    def draw_map(self, ax, variant):
        for x, y, l, w in geom.blocks_of(variant):
            ax.add_patch(Rectangle((x - l / 2, y - w / 2), l, w, color='0.6', lw=0))
        ax.set_aspect('equal')
        ax.autoscale_view()
        ax.set_xticks([])
        ax.set_yticks([])

    def fail_map(self):
        runs = [d for b in ('L1', 'L2') for d in results(self.root, b) if 'EMRA_L' in d.get('methods', {})]
        if not runs:
            return
        worlds = [w for w in geom.VARIANTS if any(d['world'] == w for d in runs)]
        n = len(worlds)
        fig, axes = plt.subplots((n + 1) // 2, 2, figsize=(W, 1.25 * ((n + 1) // 2)), squeeze=False)
        data = []
        for ax in axes.ravel()[n:]:
            ax.axis('off')
        for ax, w in zip(axes.ravel(), worlds):
            self.draw_map(ax, w)
            ax.set_title(w.replace('_', ' '))
            for d in [d for d in runs if d['world'] == w]:
                m = d['methods']['EMRA_L']
                kind = 'success' if m['success_10_5'] else 'false confident' if m['false_confident'] else 'not localized'
                mk, c = {'success': ('o', '#0072B2'), 'false confident': ('X', '#D55E00'), 'not localized': ('s', '#E69F00')}[kind]
                ax.plot(d['pose'][0], d['pose'][1], mk, color=c, ms=3.5, label=kind)
                data.append(dict(world=w, x=d['pose'][0], y=d['pose'][1], yaw=d['pose'][2], outcome=kind))
        h = OrderedDict()
        for ax in axes.ravel():
            for hh, ll in zip(*ax.get_legend_handles_labels()):
                h[ll] = hh
        fig.legend(h.values(), h.keys(), loc='lower center', ncol=3, frameon=False)
        fig.subplots_adjust(bottom=0.12)
        fig.savefig(os.path.join(self.dst, 'figs', 'loc_fail_map.pdf'), bbox_inches='tight')
        plt.close(fig)
        write_csv(os.path.join(self.dst, 'figs', 'loc_fail_map.csv'), data)

    def l2(self):
        rows = self.loc_rows(results(self.root, 'L2'))
        if not rows:
            return self.missing('L2')
        for r in rows:
            r['env'] = 'Sym' if r['world'] == 'Sym' else 'A'
        tab = aggregate(rows, ['condition', 'env', 'method'], self.LOC_M, self.LOC_Q, 'success_10_5', self.LOC_R)
        tab = [r for r in tab if r['env'] != 'all']
        self.out('tables', 'tab_loc_robust', tab)
        self.out('per_run', 'tab_loc_robust', rows)
        self.say('L2 hard cases (EMRA_L)', [dict(r, env='all') for r in tab], ['condition'],
                 [('n', 'n'), ('success', 'success_rate'), ('false conf. %', 'false_confident_pct'), ('err m (median)', 'err_xy_m_median')])

    def track(self):
        f1 = results(self.root, 'F1')
        l3 = results(self.root, 'L3')
        if not f1 and not l3:
            return self.missing('L3 / tracking (F1)')
        name = {'ONLY_L': 'EMRA_L', 'DEFAULT': 'AMCL_K'}
        rows = [dict(run=d['id'], env=d['env'], method=name[d['condition']], rep=d['rep'], **{k: d.get(k) for k in
                ('ate_rmse_m', 'yaw_err_deg', 'rpe_1m_m', 'err_stationary_m', 'err_moving_m', 'rate_hz')}, cpu_pct=d.get('loc_cpu_pct'))
                for d in f1 if d['condition'] in name]
        kid = [dict(run=d['id'], env=d['env'], method=d['condition'], rep=d['rep'], detected=d.get('detected'),
                    t_detect_s=d.get('t_detect_s'), t_recover_s=d.get('t_recover_s'), recover_success=d.get('recover_success')) for d in l3]
        tm = ('ate_rmse_m', 'yaw_err_deg', 'rpe_1m_m', 'err_stationary_m', 'err_moving_m', 'rate_hz', 'cpu_pct')
        tab = {(r['env'], r['method']): r for r in aggregate(rows, ['env', 'method'], tm, success=None)}
        for k in aggregate(kid, ['env', 'method'], ('t_detect_s', 't_recover_s'), success='recover_success', rates=(('detected', 'detected'),)):
            row = tab.setdefault((k['env'], k['method']), OrderedDict(env=k['env'], method=k['method']))
            row.update(kidnap_n=k['n'], kidnap_recover_success=k['success_rate'], kidnap_recover_ci_lo=k['success_ci_lo'],
                       kidnap_recover_ci_hi=k['success_ci_hi'], kidnap_detected_pct=k.get('detected_pct'),
                       **{x: v for x, v in k.items() if x.startswith(('t_detect_s', 't_recover_s'))})
        tab = [tab[k] for k in sorted(tab)]
        self.out('tables', 'tab_loc_track', tab)
        self.out('per_run', 'tab_loc_track', rows + [dict(k, kind='kidnap') for k in kid])
        tests = run_tests(rows, ['env', 'rep'], 'method', 'EMRA_L', ('ate_rmse_m', 'yaw_err_deg', 'err_moving_m', 'cpu_pct'), None, tag='tracking')
        tests += run_tests(kid, ['env', 'rep'], 'method', 'EMRA_L', (), 'recover_success', paired=True, tag='kidnap')
        self.out('stats', 'tab_loc_track', tests)
        self.say('L3 tracking and kidnapping', tab, ['method'], [('ATE m', 'ate_rmse_m_median'), ('moving err m', 'err_moving_m_median'),
                 ('kidnap detected %', 'kidnap_detected_pct'), ('kidnap recovered', 'kidnap_recover_success')])
        self.fig_err_time(f1)

    def fig_err_time(self, f1):
        fig, axes = plt.subplots(2, 1, figsize=(W, 2.4), sharex=True)
        data, drawn = [], False
        for ax, env in zip(axes, 'AB'):
            for cond in ('DEFAULT', 'ONLY_L'):
                ds = [d for d in f1 if d['env'] == env and d['condition'] == cond]
                series = []
                for d in ds:
                    a = table(os.path.join(d['_dir'], 'track.csv'))
                    if a:
                        e, _ = metrics.pose_errors(np.c_[a['est_x'], a['est_y'], a['est_th']], np.c_[a['gt_x'], a['gt_y'], a['gt_th']])
                        series.append((a['t'], np.where(np.isfinite(e), e, np.nan)))
                if not series:
                    continue
                t = np.arange(0, max(s[0][-1] for s in series), 0.2)
                m = np.array([np.interp(t, s[0], s[1], right=np.nan) for s in series])
                with np.errstate(all='ignore'):
                    med = np.array([np.nanmedian(c) if np.isfinite(c).any() else np.nan for c in m.T])
                label = 'EMRA L (ONLY_L)' if cond == 'ONLY_L' else 'AMCL, true start (DEFAULT)'
                ax.plot(t, med, STYLE[cond], color=COLOR[cond], label=label)
                data += [dict(env=env, config=cond, t_s=float(x), err_xy_median_m=float(y)) for x, y in zip(t, med) if np.isfinite(y)]
                drawn = True
            ax.axvspan(0, 20, color='0.9', lw=0)
            ax.set_ylabel(f'Env {env} error (m)')
        axes[0].set_title('shaded: standing still; white: driving')
        axes[1].set_xlabel('time (s)')
        axes[0].legend(frameon=False)
        if drawn:
            self.fig(fig, 'loc_err_time', data)
        plt.close('all')

    def l4(self):
        rows = []
        for env in 'AB':
            for r in read_csv(os.path.join(self.root, 'L4', f'{env}.csv')):
                ok = float(r['err_xy_m']) < 0.10 and float(r['err_yaw_deg']) < 5
                ets = int(r['evals_to_success'])
                name = 'EXHAUSTIVE' if r['method'] == 'EXHAUSTIVE' else f'{r["method"]}_{r["variant"]}'
                rows.append(dict(scan=r['scan'], env=env, optimizer=name, seed=int(r['seed']), success=ok, err_xy_m=float(r['err_xy_m']),
                                 err_yaw_deg=float(r['err_yaw_deg']), score=float(r['score']), evals=int(r['evals']),
                                 evals_to_success=ets if ets >= 0 else None, time_ms=float(r['time_ms']),
                                 near_tie_ratio=float(r['ratio']) if name == 'EXHAUSTIVE' else None))
        if not rows:
            return self.missing('L4')
        tab = aggregate(rows, ['optimizer'], ('score', 'time_ms', 'evals', 'near_tie_ratio'), ('err_xy_m', 'err_yaw_deg', 'evals_to_success'))
        self.out('tables', 'tab_loc_ablation', tab)
        self.out('per_run', 'tab_loc_ablation', rows)
        per_scan = defaultdict(list)
        for r in rows:
            per_scan[(r['scan'], r['optimizer'])].append(r)
        med = [dict(scan=s, optimizer=o, score=float(np.median([r['score'] for r in v])), err_xy_m=float(np.median([r['err_xy_m'] for r in v])),
                    success=float(np.mean([r['success'] for r in v]))) for (s, o), v in per_scan.items()]
        tests = []
        for var in ('seeded', 'raw'):
            sub = [m for m in med if m['optimizer'].endswith(var)]
            tests += run_tests(sub, ['scan'], 'optimizer', f'EMRA_{var}', ('success', 'score', 'err_xy_m'), None, tag=var)
        self.out('stats', 'tab_loc_ablation', tests)
        self.say('L4 optimiser ablation (offline)', tab, ['optimizer'],
                 [('n', 'n'), ('success', 'success_rate'), ('err m (median)', 'err_xy_m_median'), ('evals to success', 'evals_to_success_median'), ('time ms', 'time_ms_median')])

    # -------------------------------- smoother
    def s1(self):
        res = results(self.root, 'S1')
        rows = [dict(env=d['env'], planner=d['condition'], query=d['query'], **r) for d in res if d.get('planned') for r in d['rows']]
        if not rows:
            return self.missing('S1')
        for r in rows:
            r['valid'] = bool(r.get('valid'))
        m = ('time_ms',)
        q = ('length_m', 'bending', 'kappa_max', 'pct_above_kappa', 'clear_min_m', 'clear_mean_m', 'hausdorff_m')
        tab = aggregate(rows, ['env', 'planner', 'smoother'], m, q, 'valid')
        for t in tab:
            sel = [r['time_ms'] for r in rows if r['smoother'] == t['smoother'] and r['planner'] == t['planner'] and t['env'] in ('all', r['env'])
                   and r['time_ms'] is not None]
            t['valid_pct'] = 100 * t.pop('success_rate')
            t['time_ms_p95'] = float(np.percentile(sel, 95)) if sel else None
        self.out('tables', 'tab_smooth', tab)
        self.out('per_run', 'tab_smooth', rows)
        agg = defaultdict(list)
        for r in rows:
            agg[(r['env'], r['planner'], r['query'], r['smoother'])].append(r)
        med = [dict(env=k[0], planner=k[1], query=k[2], smoother=k[3], success=all(r['valid'] for r in v),
                    **{c: (float(np.median([r[c] for r in v if r.get(c) is not None])) if any(r.get(c) is not None for r in v) else None) for c in q + m})
               for k, v in agg.items()]
        tests = []
        for pl in sorted({r['planner'] for r in med}):
            tests += run_tests([r for r in med if r['planner'] == pl], ['env', 'query'], 'smoother', 'EMRA_S', q + m, 'success', tag=pl)
        self.out('stats', 'tab_smooth', tests)
        self.say('S1 smoothers (static costmap)', tab, ['planner', 'smoother'],
                 [('n', 'n'), ('valid %', 'valid_pct'), ('length m', 'length_m_median'), ('bending', 'bending_median'), ('kappa max', 'kappa_max_median'),
                  ('min clear m', 'clear_min_m_median'), ('time ms', 'time_ms_median')])
        for env in 'AB':
            d = next((d for d in res if d['env'] == env and d['query'] == 'q1' and d['condition'] == 'NAVFN'), None)
            if d and os.path.isfile(os.path.join(d['_dir'], 'paths.json')):
                self.fig_paths(env, json.load(open(os.path.join(d['_dir'], 'paths.json'))))
                break

    def fig_paths(self, env, paths):
        fig, ax = plt.subplots(figsize=(W, 2.4))
        self.draw_map(ax, env)
        data = []
        for name, p in paths.items():
            p = np.array(p)
            ax.plot(p[:, 0], p[:, 1], color=COLOR.get(name, 'k'), label=name.replace('_', ' '), lw=1.4 if name == 'EMRA_S' else 0.8,
                    ls=':' if name == 'NONE' else '-')
            data += [dict(env=env, smoother=name, i=i, x=float(x), y=float(y)) for i, (x, y) in enumerate(p)]
        ax.legend(frameon=False, loc='upper left', bbox_to_anchor=(1.0, 1.0))
        self.fig(fig, 'smooth_paths', data)

    # -------------------------------- navigation
    NAV_M = ('clear_min_m', 'cycle_ms_med', 'cycle_ms_p95', 'cycle_ms_max', 'overrun_pct', 'cpu_pct', 'cpu_total_pct', 'recoveries')
    NAV_Q = ('ttg_s', 'exec_len_m', 'mean_abs_w', 'jerk_rms', 'osc_per_m')

    def nav(self, block, tid, ref, extra=()):
        res = results(self.root, block)
        if not res:
            self.missing(block)
            return []
        cols = self.NAV_M + self.NAV_Q + tuple(extra) + ('ate_rmse_m', 't_ready_s')
        rows = [dict(run=d['id'], env=d['env'], config=d['condition'], rep=d['rep'], success=bool(d.get('success')),
                     collision=bool(d.get('collision')), reason=d.get('reason'), **{k: d.get(k) for k in cols}) for d in res]
        label = 'config' if tid == 'tab_full' else 'controller'
        for r in rows:
            r[label] = r['config']
        if label != 'config':
            for r in rows:
                del r['config']
        m = self.NAV_M + tuple(extra) + ('t_ready_s',)
        tab = aggregate(rows, ['env', label], m, self.NAV_Q + ('ate_rmse_m',), 'success', (('collision', 'collision'),))
        self.out('tables', tid, tab)
        self.out('per_run', tid, rows)
        tests = run_tests(rows, ['env', 'rep'], label, ref, self.NAV_Q + ('clear_min_m', 'cycle_ms_med', 'cpu_total_pct') + tuple(extra),
                          'success', only_success=self.NAV_Q, tag='pooled envs, indicative (n = 10)')
        self.out('stats', tid, tests)
        self.say(f'{block}', tab, [label], [('n', 'n'), ('success', 'success_rate'), ('collision %', 'collision_pct'), ('ttg s', 'ttg_s_median'),
                 ('min clear m', 'clear_min_m_median'), ('jerk', 'jerk_rms_median'), ('cycle ms p95', 'cycle_ms_p95_median'), ('cpu %', 'cpu_total_pct_median')])
        return res

    def fig_traj(self, sets, name, key):
        panels = [(b, env, res) for b, res in sets for env in 'AB' if any(d['env'] == env for d in res)]
        if not panels:
            return
        n = len(panels)
        fig, axes = plt.subplots((n + 1) // 2, 2, figsize=(W, 1.35 * ((n + 1) // 2) + 0.35), squeeze=False)
        data = []
        for ax in axes.ravel()[n:]:
            ax.axis('off')
        h = OrderedDict()
        for ax, (b, env, res) in zip(axes.ravel(), panels):
            world = next(d.get('world', env) for d in res if d['env'] == env)
            self.draw_map(ax, world)
            ax.set_title(f'{b} Env {env}' + (' (x2)' if world != env else ''))
            for d in [d for d in res if d['env'] == env]:
                a = table(os.path.join(d['_dir'], 'track.csv'))
                if not a:
                    continue
                if key == 'full' and d['rep'] != 0:
                    continue
                c = d['condition']
                line, = ax.plot(a['gt_x'], a['gt_y'], color=COLOR.get(c, 'k'), lw=0.6, alpha=0.9)
                h.setdefault(c.replace('_', ' '), line)
                data += [dict(block=b, env=env, condition=c, rep=d['rep'], t_s=float(t), x=float(x), y=float(y))
                         for t, x, y in zip(a['t'][::4], a['gt_x'][::4], a['gt_y'][::4])]
        fig.legend(h.values(), h.keys(), loc='lower center', ncol=4, frameon=False)
        fig.tight_layout(pad=0.3, rect=(0, 0.09, 1, 1))
        fig.savefig(os.path.join(self.dst, 'figs', f'{name}.pdf'))
        plt.close(fig)
        write_csv(os.path.join(self.dst, 'figs', f'{name}.csv'), data)

    def fig_timing(self, sets):
        fig, ax = plt.subplots(figsize=(W, 1.9))
        data = []
        by = defaultdict(list)
        for _, res in sets:
            for d in res:
                a = table(os.path.join(d['_dir'], 'cycles.csv'))
                if a:
                    by[d['condition']] += list(a['wall_ms'])
        if not by:
            plt.close(fig)
            return
        for c, v in sorted(by.items()):
            v = np.sort(v)
            q = np.linspace(0, 1, 201)
            x = np.quantile(v, q)
            ax.plot(x, q, color=COLOR.get(c, 'k'), label=c.replace('_', ' '))
            data += [dict(controller=c, quantile=float(a), cycle_ms=float(b)) for a, b in zip(q, x)]
        ax.axvline(50.0, color='k', ls=':', lw=0.8)
        ax.text(50.0, 0.05, ' 1/f = 50 ms', fontsize=6)
        ax.set_xscale('log')
        ax.set_xlabel('controller cycle time (ms)')
        ax.set_ylabel('CDF')
        ax.legend(frameon=False)
        self.fig(fig, 'ctrl_timing', data)

    # -------------------------------- onboard
    def t1(self):
        files = glob.glob(os.path.join(self.root, 'T1*', '*.csv')) + glob.glob(os.path.join(self.root, 'T1_smoother', 'runs', '*', 'result.json'))
        rows = []
        for host_dir, host in ((self.root, 'pi'), (os.path.join(self.root, 'desktop'), 'desktop')):
            for r in read_csv(os.path.join(host_dir, 'T1', 'calls.csv')):
                rows.append(dict(host=host, plugin=r['plugin'], mode=r['mode'], call_ms=float(r['call_ms']), cpu_pct=num(r.get('cpu_pct'))))
            for d in results(host_dir, 'T1_smoother'):
                rows += [dict(host=host, plugin=r['smoother'], mode='smooth', call_ms=r['time_ms'], cpu_pct=None) for r in d['rows']
                         if r['smoother'] != 'NONE' and r.get('time_ms') is not None]
        if not rows:
            del files
            return self.missing('T1 (copy the Pi results into <out>/T1 and <out>/T1_smoother, desktop ones under <out>/desktop/)')
        tab = OrderedDict()
        for r in rows:
            tab.setdefault((r['plugin'], r['mode']), defaultdict(list))[r['host']].append(r)
        out = []
        for (plugin, mode), hosts in tab.items():
            row = OrderedDict(plugin=plugin, mode=mode)
            for h in ('pi', 'desktop'):
                v = [x['call_ms'] for x in hosts.get(h, [])]
                c = [x['cpu_pct'] for x in hosts.get(h, []) if x['cpu_pct'] is not None]
                row.update({f'{h}_n': len(v), f'{h}_call_ms_med': float(np.median(v)) if v else None,
                            f'{h}_call_ms_p95': float(np.percentile(v, 95)) if v else None, f'{h}_call_ms_max': max(v) if v else None,
                            f'{h}_cpu_pct': float(np.mean(c)) if c else None})
            out.append(row)
        self.out('tables', 'tab_onboard', out)
        self.out('per_run', 'tab_onboard', rows)

    # -------------------------------- package
    def finish(self, make_zip):
        for block in ('L1', 'L2', 'L3', 'C1', 'C2', 'F1', 'S1'):
            for d in results(self.root, block) if block != 'S1' else []:
                dst = os.path.join(self.dst, 'configs', d['condition'], f'{block}_{d["env"] if "env" in d else d["world"]}')
                src = os.path.join(d['_dir'], 'nav2.yaml')
                if os.path.isfile(src) and not os.path.isdir(dst):
                    os.makedirs(dst)
                    shutil.copy(src, dst)
        for f in glob.glob(os.path.join(self.root, 'S1', 'stack_*', 'nav2_s1.yaml')):
            os.makedirs(os.path.join(self.dst, 'configs', 'S1'), exist_ok=True)
            shutil.copy(f, os.path.join(self.dst, 'configs', 'S1'))
        for f in glob.glob(os.path.join(geom.PKG, 'config', '*.xml')):
            shutil.copy(f, os.path.join(self.dst, 'configs'))
        for sub in ('scripts', 'envs', 'launch', 'src'):
            shutil.copytree(os.path.join(geom.PKG, sub), os.path.join(self.dst, 'scripts', sub), dirs_exist_ok=True,
                            ignore=shutil.ignore_patterns('__pycache__'))
        for f in ('facts.yaml', 'NOTES.md', 'HOW_TO_RUN.md'):
            if os.path.isfile(os.path.join(geom.PKG, f)):
                shutil.copy(os.path.join(geom.PKG, f), self.dst)
        counts, bags, errors = [], [], []
        for block in ('L1', 'L1b', 'F1', 'C1', 'C2', 'L2', 'L3', 'S1'):
            res = results(self.root, block)
            fake = sum(d.get('backend') == 'fake' for d in res)
            counts.append(f'| {block} | {len(res)} | {sum(d.get("wall_s", 0) for d in res) / 60:.1f} |' + (f' **{fake} FAKE-backend runs**' if fake else ''))
            errors += glob.glob(os.path.join(self.root, block, 'runs', '*', 'harness_error.txt'))
        for d in glob.glob(os.path.join(self.root, '*', 'runs', '*', 'bag')):
            size = sum(os.path.getsize(os.path.join(r, f)) for r, _, fs in os.walk(d) for f in fs)
            bags.append(f'- {d} ({size / 1e6:.0f} MB)')
        plain = open(os.path.join(geom.PKG, 'PLUGINS.md')).read() if os.path.isfile(os.path.join(geom.PKG, 'PLUGINS.md')) else ''
        with open(os.path.join(self.dst, 'SUMMARY.md'), 'w') as f:
            f.write(f'# EMRA-Nav simulation results ({time.strftime("%Y-%m-%d")})\n\nGenerated from `{self.root}`. '
                    'Commentary, surprises, deviations and reruns: to be completed after reading the results.\n\n')
            f.write('| block | finished runs | run time (min) |\n|---|---|---|\n' + '\n'.join(counts) + '\n')
            f.write('\n'.join(self.headline) + '\n')
            if self.notes:
                f.write('\n## Not available\n' + '\n'.join(self.notes) + '\n')
            if errors:
                f.write('\n## Harness errors (retried on resume)\n' + '\n'.join(f'- {e}' for e in errors) + '\n')
            f.write('\n## Raw data on disk\n' + f'- {self.root} (all runs, logs)\n' + '\n'.join(bags) + '\n\n' + plain)
        if make_zip:
            z = os.path.join(self.root, f'emra_nav_sim_results_{time.strftime("%Y%m%d")}.zip')
            with zipfile.ZipFile(z, 'w', zipfile.ZIP_DEFLATED) as zf:
                for r, _, fs in os.walk(self.dst):
                    for fn in fs:
                        p = os.path.join(r, fn)
                        zf.write(p, os.path.relpath(p, self.dst))
            print(f'package: {z} ({os.path.getsize(z) / 1e6:.1f} MB)')

    def build(self, make_zip=True):
        self.l1()
        self.l2()
        self.fail_map()
        self.track()
        self.l4()
        self.s1()
        c1 = self.nav('C1', 'tab_ctrl', 'EMRA_C')
        c2 = self.nav('C2', 'tab_ctrl_dyn', 'EMRA_C', ('dmin_obstacle_m',))
        f1 = self.nav('F1', 'tab_full', 'EMRA_FULL')
        self.fig_traj([('C1', c1), ('C2', c2)], 'ctrl_traj', 'ctrl')
        self.fig_traj([('F1', f1)], 'full_traj', 'full')
        self.fig_timing([('C1', c1), ('C2', c2)])
        self.t1()
        self.finish(make_zip)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', default=runner.DEFAULT_OUT)
    ap.add_argument('--package', default='', help='folder to build (default <out>/package)')
    ap.add_argument('--no-zip', action='store_true')
    a = ap.parse_args()
    dst = a.package or os.path.join(a.out, 'package')
    if os.path.isdir(dst):
        shutil.rmtree(dst)                                   # derived files only: rebuilt from the runs every time
    Package(a.out, dst).build(not a.no_zip)
    print(f'tables, figures and stats in {dst}')


if __name__ == '__main__':
    main()
