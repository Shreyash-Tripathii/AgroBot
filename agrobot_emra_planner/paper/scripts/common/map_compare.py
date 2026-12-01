#!/usr/bin/env python3
"""env_X/map_compare.png (real | sim | overlay) and env_X/map_metrics.yaml"""
import numpy as np, yaml, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
import sys; sys.path.insert(0, '/home/shreyash/emra_results/scripts/common')
from map_geometry import load
from scipy import ndimage

def bottleneck(m, q):
    """Narrowest passage on the best route from start to goal: the largest r such that start and goal are connected
    through free cells with distance-to-obstacle >= r; returned as a width 2r (m). Binary search on connectivity."""
    free = m['free']; edt = ndimage.distance_transform_edt(free) * m['res']
    ci = lambda p: (int((p[1] - m['oy']) / m['res']), int((p[0] - m['ox']) / m['res']))
    a, b = ci(q['start']), ci(q['goal']); lo, hi = 0.0, float(min(edt[a], edt[b]))
    for _ in range(30):
        r = 0.5 * (lo + hi); lab, _n = ndimage.label(edt >= r)
        if lab[a] > 0 and lab[a] == lab[b]: lo = r
        else: hi = r
    return 2 * lo

def gap_min(m, queries):
    return float(min(bottleneck(m, q) for q in queries.values()))

for e in 'AB':
    mr, ms = load(e, 'map_real'), load(e, 'map_sim')
    queries = yaml.safe_load(open(f'/home/shreyash/emra_results/env_{e}/queries.yaml'))
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.2))
    for a, m, t in ((ax[0], mr, 'map_real'), (ax[1], ms, 'map_sim')):
        H, W = m['pgm'].shape
        a.imshow(m['pgm'], cmap='gray', origin='lower', extent=[m['ox'], m['ox'] + W * m['res'], m['oy'], m['oy'] + H * m['res']]); a.set_title(f'Env {e}: {t}')
    # overlay in the shared (world) frame
    def mask(m, shape, ox, oy, res):
        out = np.zeros(shape, bool)
        rr, cc = np.nonzero(m['occ']); x = m['ox'] + (cc + .5) * m['res']; y = m['oy'] + (rr + .5) * m['res']
        i = ((y - oy) / res).astype(int); j = ((x - ox) / res).astype(int); ok = (i >= 0) & (j >= 0) & (i < shape[0]) & (j < shape[1]); out[i[ok], j[ok]] = True
        return out
    ox = min(mr['ox'], ms['ox']) - .1; oy = min(mr['oy'], ms['oy']) - .1; res = mr['res']
    ext = (max(mr['ox'] + mr['pgm'].shape[1] * res, ms['ox'] + ms['pgm'].shape[1] * res) + .1, max(mr['oy'] + mr['pgm'].shape[0] * res, ms['oy'] + ms['pgm'].shape[0] * res) + .1)
    shape = (int((ext[1] - oy) / res), int((ext[0] - ox) / res))
    a_, b_ = mask(mr, shape, ox, oy, res), mask(ms, shape, ox, oy, res)
    rgb = np.ones(shape + (3,)); rgb[a_ & ~b_] = (0.85, 0.1, 0.1); rgb[b_ & ~a_] = (0.1, 0.3, 0.9); rgb[a_ & b_] = (0, 0, 0)
    ax[2].imshow(rgb, origin='lower', extent=[ox, ext[0], oy, ext[1]]); ax[2].set_title('walls: black = both, red = real only, blue = sim only')
    # agreement of occupied cells (within 1 cell tolerance)
    da = ndimage.distance_transform_edt(~a_) * res; db = ndimage.distance_transform_edt(~b_) * res
    sim_to_real = float(np.mean(da[b_])); real_to_sim = float(np.mean(db[a_]))
    plt.tight_layout(); plt.savefig(f'/home/shreyash/emra_results/env_{e}/map_compare.png', dpi=90); plt.close()
    H, W = mr['occ'].shape
    met = dict(size_cells=[int(W), int(H)], size_m=[round(W * mr['res'], 3), round(H * mr['res'], 3)], resolution_m=mr['res'],
               occupied_percent=round(100 * float(mr['occ'].mean()), 2), solid_percent_incl_blocks=round(100 * float(mr['solid'].mean()), 2),
               free_percent=round(100 * float(mr['free'].mean()), 2), free_area_m2=round(float(mr['free'].sum() * mr['res'] ** 2), 2),
               smallest_gap_m=round(gap_min(mr, queries), 3), bottleneck_width_per_query_m={k: round(float(bottleneck(mr, v)), 3) for k, v in queries.items()}, map_sim_vs_real_mean_wall_dist_m=round((sim_to_real + real_to_sim) / 2, 4),
               map_sim_size_cells=[int(ms['pgm'].shape[1]), int(ms['pgm'].shape[0])])
    yaml.safe_dump(met, open(f'/home/shreyash/emra_results/env_{e}/map_metrics.yaml', 'w'), sort_keys=False)
    print(e, met)
