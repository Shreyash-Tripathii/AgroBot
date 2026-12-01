#!/usr/bin/env python3
"""Fit the pixel->map transform of the RViz start/goal screenshots to map_real.pgm (walls <-> black pixels)."""
import numpy as np, yaml, json, sys
from PIL import Image
from scipy import ndimage, optimize

def load(env):
    d = f'/home/shreyash/emra_results/env_{env}/'
    y = yaml.safe_load(open(d + 'map_real.yaml'))
    pgm = np.array(Image.open(d + 'map_real.pgm'))
    occ = (255.0 - pgm) / 255.0 > y['occupied_thresh']
    im = np.array(Image.open(d + f'env_{env}_start_goal.png').convert('RGB')).astype(int)
    return y, pgm, occ, im

def fit(env):
    y, pgm, occ, im = load(env)
    H, W = occ.shape
    blk = (im.sum(axis=2) < 20)
    blk[int(im.shape[0] * 0.855):] = False          # caption strip
    dt = ndimage.distance_transform_edt(~blk)
    rr, cc = np.nonzero(occ)
    def cost(p):
        u0, v0, sx, sy = p
        u = u0 + sx * (cc + 0.5); v = v0 + sy * (rr + 0.5)
        ui = np.clip(np.round(u).astype(int), 0, im.shape[1] - 1); vi = np.clip(np.round(v).astype(int), 0, im.shape[0] - 1)
        return dt[vi, ui].mean()
    nb = np.argwhere(im.sum(axis=2) > 120)             # map region bbox as the starting guess
    nb = nb[nb[:, 0] < im.shape[0] * 0.855]
    v0, u0 = nb.min(axis=0); v1, u1 = nb.max(axis=0)
    p0 = [u0, v0, (u1 - u0) / W, (v1 - v0) / H]
    best = None
    for du in (-20, 0, 20):
        for dv in (-20, 0, 20):
            r = optimize.minimize(cost, [p0[0] + du, p0[1] + dv, p0[2], p0[3]], method='Nelder-Mead',
                                  options={'xatol': 0.05, 'fatol': 1e-4, 'maxiter': 4000})
            if best is None or r.fun < best.fun: best = r
    return best.x, best.fun, p0

if __name__ == '__main__':
    out = {}
    for e in 'AB':
        p, f, p0 = fit(e)
        out[e] = dict(u0=p[0], v0=p[1], sx=p[2], sy=p[3], mean_wall_dist_px=f)
        print(e, 'u0 %.1f v0 %.1f sx %.3f sy %.3f  mean wall-to-wall dist %.2f px (init %s)' % (*p, f, np.round(p0, 2)))
    json.dump(out, open('/home/shreyash/emra_results/scripts/common/png_registration.json', 'w'), indent=1)
