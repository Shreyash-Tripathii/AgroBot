#!/usr/bin/env python3
"""Keep every start/goal >= MIN_CLEAR from occupied cells in BOTH map_real and map_sim (occupied-only, as the costmap sees it)."""
import numpy as np, yaml, sys
sys.path.insert(0, '/home/shreyash/emra_results/scripts/common')
from map_geometry import load
from scipy import ndimage
MIN_CLEAR = 0.30
def edt(e, name):
    m = load(e, name); return ndimage.distance_transform_edt(~m['occ']) * m['res'], m
log = []
for e in 'AB':
    E = [edt(e, 'map_real'), edt(e, 'map_sim')]
    f = f'/home/shreyash/emra_results/env_{e}/queries.yaml'; Q = yaml.safe_load(open(f))
    def clr(x, y): return min(d[int((y - m['oy']) / m['res']), int((x - m['ox']) / m['res'])] for d, m in E)
    for q, v in Q.items():
        for kind in ('start', 'goal'):
            x, y = v[kind][:2]; c0 = clr(x, y)
            if c0 >= MIN_CLEAR: continue
            best = None
            for dx in np.arange(-0.25, 0.2501, 0.025):
                for dy in np.arange(-0.25, 0.2501, 0.025):
                    if clr(x + dx, y + dy) >= MIN_CLEAR and (best is None or np.hypot(dx, dy) < best[0]): best = (np.hypot(dx, dy), x + dx, y + dy)
            if best:
                v[kind][0], v[kind][1] = round(float(best[1]), 3), round(float(best[2]), 3)
                log.append(f'{e} {q} {kind}: ({x},{y}) clearance {c0:.2f} m -> ({v[kind][0]},{v[kind][1]}), moved {best[0]:.3f} m' + ('  [REAL ROBOT QUERY]' if v.get('real_robot') else ''))
            else: log.append(f'{e} {q} {kind}: clearance {c0:.2f} m, no point within 0.25 m reaches {MIN_CLEAR} m')
    yaml.safe_dump(Q, open(f, 'w'), default_flow_style=None, sort_keys=True)
    for q, v in Q.items(): print(e, q, 'start %.2f goal %.2f m' % (clr(*v['start'][:2]), clr(*v['goal'][:2])))
if log:
    open('/home/shreyash/emra_results/NOTES.md', 'a').write('\n- Query nudge #2 (clearance >= 0.30 m in map_real AND map_sim, occupied cells only):\n' + ''.join(f'  - {l}\n' for l in log))
print('\n'.join(log) or 'no changes')
