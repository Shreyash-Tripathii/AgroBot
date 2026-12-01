#!/usr/bin/env python3
"""G1-based figures + tab_maps.csv: paths_A/B, boxplots, voronoi_B, centring, open_detour"""
import csv, glob, json, os, sys
import numpy as np, yaml
sys.path.insert(0, os.path.dirname(__file__))
from metrics import EnvCtx, ROOT
from tabutil import write_csv
from plotstyle import plt, COL, lab, W1
from PIL import Image
ORDER = ['NAVFN', 'SMAC2D', 'SMACH', 'THETA', 'SEED_ONLY', 'EMRA_RAND', 'MRA', 'PSO', 'GWO', 'WOA', 'ASEMRA']
R = list(csv.DictReader(open(f'{ROOT}/tables/g1_per_run.csv')))
def fl(x):
    try: return float(x)
    except ValueError: return float('nan')

def tab_maps():
    rows = []
    for e in 'AB':
        m = yaml.safe_load(open(f'{ROOT}/env_{e}/map_metrics.yaml')); rg = yaml.safe_load(open(f'{ROOT}/env_{e}/regions.yaml'))
        c = list(rg['corridors'].values())[0]
        rows.append(dict(env=e, size_m=f"{m['size_m'][0]} x {m['size_m'][1]}", resolution_m=m['resolution_m'], occupied_pct=m['occupied_percent'], free_area_m2=m['free_area_m2'],
                         narrowest_query_bottleneck_m=m['smallest_gap_m'], corridor_width_m=c['width_m'], map_sim_vs_real_wall_dist_cm=round(100 * m['map_sim_vs_real_mean_wall_dist_m'], 1)))
    write_csv(f'{ROOT}/tables/tab_maps.csv', rows)

def paths(env):
    ctx = EnvCtx(env); fig, axs = plt.subplots(1, 3, figsize=(7.16, 2.5))
    for ax, q in zip(axs, ('q1', 'q2', 'q3')):
        ax.imshow(np.where(ctx.occ, 0.0, 0.93), cmap='gray', vmin=0, vmax=1, origin='lower', extent=[ctx.ox, ctx.ox + ctx.occ.shape[1] * ctx.res, ctx.oy, ctx.oy + ctx.occ.shape[0] * ctx.res])
        for pl in ORDER:
            f = f'{ROOT}/raw/G1/{env}/{pl}/{q}_run1.json'
            if not os.path.exists(f): continue
            r = json.load(open(f))
            if not r['success'] or not r['final_path']: continue
            p = np.array(r['final_path']); ax.plot(p[:, 0], p[:, 1], color=COL[pl], lw=1.6 if pl == 'ASEMRA' else 0.8, label=lab(pl), zorder=5 if pl == 'ASEMRA' else 3)
            if pl == 'ASEMRA' and r.get('seed_path'): s = np.array(r['seed_path']); ax.plot(s[:, 0], s[:, 1], '--', color='k', lw=0.7, label='A* seed')
        Q = ctx.queries[q]; ax.plot(*Q['start'][:2], 'o', color='#009E73', ms=5, mec='k', zorder=6); ax.plot(*Q['goal'][:2], 's', color='#D55E00', ms=5, mec='k', zorder=6)
        ax.set_title(f'Env {env}, {q}'); ax.set_aspect('equal'); ax.tick_params(labelsize=6)
    h, l = axs[0].get_legend_handles_labels(); fig.legend(h, l, loc='lower center', ncol=6, frameon=False, fontsize=6.5)
    plt.tight_layout(rect=(0, 0.1, 1, 1)); plt.savefig(f'{ROOT}/figs/paths_{env}.pdf'); plt.close()

def boxplots():
    mets = (('f_B', r'$f_B$', True), ('kappa_max', r'max $\kappa$ (1/m)', True), ('kappa_viol_pct', r'$\kappa>2$ (%)', False), ('clear_min', 'min clearance (m)', False), ('f_V', r'$f_V$', False), ('time_ms', 'plan time (ms)', True))
    fig, axs = plt.subplots(2, 6, figsize=(7.16, 3.6))
    pls = [p for p in ORDER]
    for i, env in enumerate('AB'):
        for j, (k, yl, lg) in enumerate(mets):
            ax = axs[i][j]; data = []
            for p in pls:
                v = [fl(r[k]) for r in R if r['env'] == env and r['planner'] == p and (k == 'time_ms' or r['success'] == 'True')]; data.append([x for x in v if x == x])
            bp = ax.boxplot(data, vert=False, widths=0.6, patch_artist=True, showfliers=False, medianprops=dict(color='k', lw=0.8))
            for patch, p in zip(bp['boxes'], pls): patch.set_facecolor(COL[p]); patch.set_alpha(0.85); patch.set_linewidth(0.5)
            if lg: ax.set_xscale('log')
            ax.set_yticks(range(1, len(pls) + 1)); ax.set_yticklabels([lab(p) for p in pls] if j == 0 else [], fontsize=6)
            if i == 1: ax.set_xlabel(yl, fontsize=7)
            else: ax.set_title(yl, fontsize=7)
            ax.tick_params(labelsize=6)
        axs[i][0].set_ylabel(f'Env {env}', fontsize=8)
    plt.tight_layout(); plt.savefig(f'{ROOT}/figs/boxplots.pdf'); plt.close()

def voronoi_B():
    ctx = EnvCtx('B'); fig, axs = plt.subplots(1, 2, figsize=(7.16, 2.7)); ext = [ctx.ox, ctx.ox + ctx.occ.shape[1] * ctx.res, ctx.oy, ctx.oy + ctx.occ.shape[0] * ctx.res]
    for ax, q in zip(axs, ('q1', 'q2')):
        im = ax.imshow(np.where(ctx.occ, np.nan, ctx.rho), cmap='Blues', vmin=0, vmax=1, origin='lower', extent=ext); ax.imshow(np.where(ctx.occ, 1.0, np.nan), cmap='gray_r', vmin=0, vmax=1, origin='lower', extent=ext)
        for pl in ('NAVFN', 'SMAC2D', 'PSO', 'ASEMRA'):
            f = f'{ROOT}/raw/G1/B/{pl}/{q}_run1.json'
            if os.path.exists(f):
                p = np.array(json.load(open(f))['final_path'])
                if len(p): ax.plot(p[:, 0], p[:, 1], color=COL[pl], lw=1.6 if pl == 'ASEMRA' else 0.9, label=lab(pl))
        ax.set_title(f'Env B {q}: Voronoi field $\\rho_V$ and paths'); ax.set_aspect('equal'); ax.tick_params(labelsize=6)
    axs[0].legend(frameon=False, fontsize=6, loc='lower left'); fig.colorbar(im, ax=axs, fraction=0.025, label=r'$\rho_V$')
    plt.savefig(f'{ROOT}/figs/voronoi_B.pdf', bbox_inches='tight'); plt.close()

def centring_and_detour():
    pls = [p for p in ORDER if p != 'EMRA_RAND']
    fig, axs = plt.subplots(1, 2, figsize=(7.16, 2.4))
    for env, c in (('A', 0.0), ('B', 0.4)):
        for i, p in enumerate(pls):
            v = [fl(r['centre_mean']) for r in R if r['env'] == env and r['planner'] == p and r['success'] == 'True']; v = [x for x in v if x == x]
            axs[0].plot([i + c] * len(v), [100 * x for x in v], '.', color=COL[p], ms=2, alpha=0.5) if v else None
            if v: axs[0].plot([i + c], [100 * np.mean(v)], '_', color='k', ms=9, mew=1.2)
    axs[0].set_xticks([i + 0.2 for i in range(len(pls))]); axs[0].set_xticklabels([lab(p) for p in pls], rotation=45, ha='right'); axs[0].set_ylabel('mean lateral offset from centre line (cm)')
    axs[0].set_title('corridor centring (left dots: Env A gap, right: Env B corridor; only traversing paths)', fontsize=6.5)
    keys = ('detour_A_bottom', 'detour_B_bottom', 'detour_B_top'); 
    for k, (key, cc) in enumerate(zip(keys, ('#0072B2', '#D55E00', '#009E73'))):
        for i, p in enumerate(pls):
            v = [fl(r[key]) for r in R if r['planner'] == p and r['success'] == 'True' and key in r]; v = [x for x in v if x == x]
            if v: axs[1].plot([i + 0.25 * (k - 1)], [np.mean(v)], 'o', color=cc, ms=3, label=key.replace('detour_', '') if i == 0 else None)
    axs[1].axhline(1.0, color='0.6', lw=0.6); axs[1].set_xticks(range(len(pls))); axs[1].set_xticklabels([lab(p) for p in pls], rotation=45, ha='right')
    axs[1].set_ylabel('detour ratio (path / chord) in open areas'); axs[1].legend(frameon=False, fontsize=6)
    plt.tight_layout(); plt.savefig(f'{ROOT}/figs/centring.pdf'); plt.savefig(f'{ROOT}/figs/open_detour.pdf'); plt.close()

if __name__ == '__main__':
    os.makedirs(f'{ROOT}/figs', exist_ok=True)
    tab_maps(); paths('A'); paths('B'); boxplots(); voronoi_B(); centring_and_detour(); print('figs written:', sorted(os.listdir(f'{ROOT}/figs')))
