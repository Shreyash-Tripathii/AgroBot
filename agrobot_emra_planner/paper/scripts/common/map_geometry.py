#!/usr/bin/env python3
"""Shared helpers: load map_real, split it into solid cells (walls + enclosed unknown interiors of blocks)."""
import numpy as np, yaml
from PIL import Image
from scipy import ndimage

def load(env, name='map_real'):
    d = f'/home/shreyash/emra_results/env_{env}/'
    y = yaml.safe_load(open(d + f'{name}.yaml'))
    pgm = np.flipud(np.array(Image.open(d + y['image'])))          # row 0 = south (y up)
    res = y['resolution']; ox, oy = y['origin'][:2]
    occ = (255.0 - pgm) / 255.0 > y['occupied_thresh']
    unk = (pgm > 200) & (pgm < 250)
    free = pgm >= 250
    # unknown regions that are enclosed by obstacles (block interiors): not connected to the image border
    lab, n = ndimage.label(unk)
    border = set(np.unique(np.concatenate([lab[0], lab[-1], lab[:, 0], lab[:, -1]])))
    holes = np.zeros_like(occ)
    for i in range(1, n + 1):
        if i not in border: holes |= lab == i
    return dict(pgm=pgm, res=res, ox=ox, oy=oy, occ=occ, unk=unk, free=free, holes=holes, solid=occ | holes, env=env)

def cell_to_xy(m, c, r):
    return m['ox'] + (c + 0.5) * m['res'], m['oy'] + (r + 0.5) * m['res']

if __name__ == '__main__':
    for e in 'AB':
        m = load(e); res = m['res']; H, W = m['occ'].shape
        print(f'Env {e}: {W}x{H} cells = {W*res:.2f} x {H*res:.2f} m, origin ({m["ox"]:.3f},{m["oy"]:.3f}), occupied {m["occ"].sum()} cells')
        lab, n = ndimage.label(m['holes'])
        for i in range(1, n + 1):
            rr, cc = np.nonzero(lab == i)
            x0, y0 = cell_to_xy(m, cc.min() - 0.5, rr.min() - 0.5); x1, y1 = cell_to_xy(m, cc.max() + 0.5, rr.max() + 0.5)
            print(f'  enclosed block {i}: area {len(rr)*res*res:.3f} m2, bbox x[{x0:.2f},{x1:.2f}] y[{y0:.2f},{y1:.2f}]')
        # free-space extent
        rr, cc = np.nonzero(m['free']); 
        x0, y0 = cell_to_xy(m, cc.min(), rr.min()); x1, y1 = cell_to_xy(m, cc.max(), rr.max())
        print(f'  free-space bbox x[{x0:.2f},{x1:.2f}] y[{y0:.2f},{y1:.2f}]; (0,0) free? {bool(m["free"][int((0-m["oy"])/res), int((0-m["ox"])/res)])}')
