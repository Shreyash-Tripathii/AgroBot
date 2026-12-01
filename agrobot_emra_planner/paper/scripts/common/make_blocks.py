#!/usr/bin/env python3
"""map_real -> env_X/blocks.csv: the solid cells (occupied + enclosed unknown interiors) as axis-aligned boxes
(row-run merging; a 1-cell-thick tilted wall becomes a staircase of boxes). World frame == map_real frame."""
import csv, sys
import numpy as np
sys.path.insert(0, '/home/shreyash/emra_results/scripts/common')
from map_geometry import load

HEIGHT = 0.6      # m; the lidar never passes over them (user: block heights are more than enough)

def boxes(m):
    s = m['solid']; H, W = s.shape; res = m['res']
    runs = {}                                            # (c0, c1) -> open box [r_start, r_end]
    out = []
    for r in range(H + 1):
        cur = set()
        if r < H:
            c = 0
            while c < W:
                if s[r, c]:
                    c0 = c
                    while c < W and s[r, c]: c += 1
                    cur.add((c0, c))                      # [c0, c)
                else: c += 1
        for k in list(runs):
            if k not in cur:
                out.append((k[0], k[1], runs.pop(k)[0], r))   # [c0,c1) x [r0,r)
        for k in cur:
            if k not in runs: runs[k] = [r]
    return out

if __name__ == '__main__':
    for e in 'AB':
        m = load(e); res = m['res']; bx = boxes(m)
        rows = []
        for i, (c0, c1, r0, r1) in enumerate(bx):
            L, Wd = (c1 - c0) * res, (r1 - r0) * res
            rows.append((i, m['ox'] + (c0 + c1) / 2 * res, m['oy'] + (r0 + r1) / 2 * res, 0.0, L, Wd, HEIGHT))
        with open(f'/home/shreyash/emra_results/env_{e}/blocks.csv', 'w', newline='') as f:
            w = csv.writer(f); w.writerow(['id', 'x_m', 'y_m', 'yaw_deg', 'length_m', 'width_m', 'height_m'])
            for r in rows: w.writerow([r[0]] + [f'{v:.4f}' for v in r[1:]])
        cover = np.zeros_like(m['solid'])
        for c0, c1, r0, r1 in bx: cover[r0:r1, c0:c1] = True
        print(f'Env {e}: {len(bx)} boxes, covers {cover.sum()} of {m["solid"].sum()} solid cells, exact={np.array_equal(cover, m["solid"])}')
