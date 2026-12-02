#!/usr/bin/env python3
"""Offline study behind the kidnap-detection rule (no Gazebo, ray-cast scans): what EMRA-L's tracker scores when right
and after a kidnap, which fixed thresholds would separate them, and what a global cross-check would see.

  study_kidnap.py OUTDIR            (sourced workspace; a Python re-implementation of the tracker window, about 2 min)
"""
import sys, csv, math, subprocess, os
import numpy as np
from scipy import ndimage
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from lib import geom, configs
import run_offline
S = sys.argv[1]; N = 200
os.makedirs(S, exist_ok=True)
def field(m):
    occ = m.occupied
    er = ndimage.binary_erosion(occ, structure=ndimage.generate_binary_structure(2, 1), border_value=0)
    d = ndimage.distance_transform_edt(~(occ & ~er)) * m.res
    return np.where(d < 0.5, np.exp(-0.5 * (d / 0.1) ** 2), 0.0)
def points(r, amin, inc):
    ok = np.flatnonzero(np.isfinite(r) & (r <= 8.0))
    idx = ok[(np.arange(min(180, len(ok))) * len(ok) / min(180, len(ok))).astype(int)]
    a = amin + idx * inc
    return 0.1 + r[idx] * np.cos(a), r[idx] * np.sin(a)
def tracked(F, m, sx, sy, c):
    dx = np.arange(-0.25, 0.251, 0.05); dt = np.linspace(-0.17, 0.17, 11)
    X, Y, T = [g.ravel() for g in np.meshgrid(c[0] + dx, c[1] + dx, c[2] + dt, indexing='ij')]
    px = X[:, None] + np.cos(T)[:, None] * sx - np.sin(T)[:, None] * sy
    py = Y[:, None] + np.sin(T)[:, None] * sx + np.cos(T)[:, None] * sy
    i = ((px - m.ox) / m.res).astype(int); j = ((py - m.oy) / m.res).astype(int)
    inside = (px >= m.ox) & (py >= m.oy) & (i < m.w) & (j < m.h)
    sc = np.where(inside, F[np.clip(j, 0, m.h - 1), np.clip(i, 0, m.w - 1)], 0).mean(1)
    pen = 0.05 * (((X - c[0]) ** 2 + (Y - c[1]) ** 2) / 0.15 ** 2 + (T - c[2]) ** 2 / 0.2 ** 2)
    k = int(np.argmax(sc - pen)); return sc[k], (X[k], Y[k], T[k])
params = configs.write_loc_params(os.path.join(S, 'p.txt'))
allrows = []
for var in ('A', 'B', 'A_noise3', 'A_moved', 'A_unmapped'):
    m = geom.Map(geom.map_yaml_of(var)); F = field(m); blocks = geom.blocks_of(var); rng = np.random.default_rng(11)
    truth = geom.sample_poses(var, N, 9100); other = geom.sample_poses(var, 4 * N, 9200)
    bank, rows = [], []
    for k, gt in enumerate(truth):
        r, amin, inc = geom.raycast(gt, blocks)
        sig = 0.03 if var == 'A_noise3' else 0.01
        r = np.where(np.isfinite(r), r + rng.normal(0, sig, len(r)), np.inf)
        sx, sy = points(r, amin, inc)
        good = tracked(F, m, sx, sy, (gt[0] + rng.normal(0, .03), gt[1] + rng.normal(0, .03), gt[2] + rng.normal(0, .03)))
        wp = next(p for p in other[k:] if math.hypot(p[0] - gt[0], p[1] - gt[1]) >= 1.5)
        bad = tracked(F, m, sx, sy, wp)
        rows.append(dict(var=var, id=f'k{k:03d}', gt=gt, good=good, bad=bad))
        bank.append(f'k{k:03d} {amin:.8f} {inc:.10f} 0.15 12.0 0.1 0 0 {gt[0]} {gt[1]} {gt[2]} {len(r)} ' + ' '.join('inf' if not np.isfinite(v) else f'{v:.4f}' for v in r) + '\n')
    bf = os.path.join(S, var + '.bank'); open(bf, 'w').write(''.join(bank))
    out = os.path.join(S, var + '.csv')
    subprocess.run([run_offline.tool(), '--map', m.pgm, str(m.res), str(m.ox), str(m.oy), '--bank', bf, '--params', params, '--mode', 'global', '--seeds', '1', '--out', out], check=True, capture_output=True)
    g = {x['scan']: x for x in csv.DictReader(open(out))}
    for x in rows: x['g'] = g[x['id']]
    allrows += rows
    q = lambda v: ' / '.join(f'{np.percentile(v, p):.2f}' for p in (5, 50, 95))
    print(f'{var:11s} tracker score (p5/50/95)  right: {q([x["good"][0] for x in rows])}   kidnapped: {q([x["bad"][0] for x in rows])}   '
          f'global: accepted {np.mean([x["g"]["accepted"]=="1" for x in rows]):.0%}, wrong-accept {np.mean([x["g"]["accepted"]=="1" and float(x["g"]["err_xy_m"])>0.25 for x in rows]):.1%}')
def rule_thr(x, key, t): return x[key][0] < t
def rule_check(x, key, margin):
    g = x['g']; s, p = x[key]
    if g['accepted'] != '1': return False
    far = math.hypot(float(g['x']) - p[0], float(g['y']) - p[1]) > 0.3 or abs(math.remainder(float(g['th']) - p[2], 2 * math.pi)) > 0.35
    return far and float(g['score']) - s > margin
print('\nrule (single check)                 variant      detects kidnap   false alarm when right')
for name, fn in [('min_score 0.20 (today)', lambda x, k: rule_thr(x, k, .2))] + [(f'min_score {t}', lambda x, k, t=t: rule_thr(x, k, t)) for t in (.5, .6, .7)] + \
        [(f'global cross-check, margin {mg}', lambda x, k, mg=mg: rule_check(x, k, mg)) for mg in (.05, .10, .15, .20)]:
    for var in ('A', 'B', 'A_noise3', 'A_moved', 'A_unmapped'):
        rs = [x for x in allrows if x['var'] == var]
        print(f'{name:34s}  {var:11s}  {np.mean([fn(x, "bad") for x in rs]):10.1%}   {np.mean([fn(x, "good") for x in rs]):12.1%}')
