#!/usr/bin/env python3
"""Path metrics exactly as in Task 1 sec. 6 (resample at the costmap resolution first); shared by G1/G6 analysis."""
import math, os, struct
import numpy as np, yaml
from PIL import Image
from scipy import ndimage
from scipy.spatial import cKDTree

ROOT = os.path.expanduser('~/emra_results')
KAPPA_MAX = 2.0
STEP = 0.05
CIRC_R = 0.2306      # footprint half-diagonal (0.345 x 0.305 m)

class EnvCtx:
    def __init__(self, env, map_name='map_sim'):
        d = f'{ROOT}/env_{env}/'
        y = yaml.safe_load(open(d + f'{map_name}.yaml'))
        pgm = np.flipud(np.array(Image.open(d + y['image'])))
        self.env, self.res = env, y['resolution']; self.ox, self.oy = y['origin'][:2]
        self.occ = (255.0 - pgm) / 255.0 > y['occupied_thresh']
        self.edt = ndimage.distance_transform_edt(~self.occ) * self.res
        rr, cc = np.nonzero(self.occ)
        self._cells = np.stack([self.ox + (cc + .5) * self.res, self.oy + (rr + .5) * self.res], 1); self._tree = cKDTree(self._cells)
        raw = open(d + 'rho_v.bin', 'rb').read()
        w, h = struct.unpack('ii', raw[:8]); res, ox, oy = struct.unpack('ddd', raw[8:32])
        self.rho = np.frombuffer(raw, np.float32, w * h, 32).reshape(h, w)
        self.dv = np.frombuffer(raw, np.float32, w * h, 32 + 4 * w * h).reshape(h, w)
        self.regions = yaml.safe_load(open(d + 'regions.yaml'))
        self.queries = yaml.safe_load(open(d + 'queries.yaml'))

    def bilinear(self, g, x, y):
        fx = (x - self.ox) / self.res - 0.5; fy = (y - self.oy) / self.res - 0.5
        x0 = np.floor(fx).astype(int); y0 = np.floor(fy).astype(int); tx = fx - x0; ty = fy - y0
        H, W = g.shape
        xa, xb = np.clip(x0, 0, W - 1), np.clip(x0 + 1, 0, W - 1); ya, yb = np.clip(y0, 0, H - 1), np.clip(y0 + 1, 0, H - 1)
        return (g[ya, xa] * (1 - tx) + g[ya, xb] * tx) * (1 - ty) + (g[yb, xa] * (1 - tx) + g[yb, xb] * tx) * ty

    def clearance(self, x, y, cap=1.0):
        """exact distance from each point to the nearest occupied cell SQUARE (same definition as the planner's validator), capped"""
        out = np.full(len(x), cap)
        near = self._tree.query_ball_point(np.stack([x, y], 1), r=cap + self.res)
        h = 0.5 * self.res
        for i, idx in enumerate(near):
            if idx:
                c = self._cells[idx]; d = np.hypot(np.maximum(np.abs(c[:, 0] - x[i]) - h, 0), np.maximum(np.abs(c[:, 1] - y[i]) - h, 0))
                out[i] = min(cap, d.min())
        return out

def resample(pts, step=STEP):
    p = np.asarray(pts, float)
    if len(p) < 2: return p
    d = np.hypot(*np.diff(p, axis=0).T); s = np.concatenate([[0], np.cumsum(d)])
    if s[-1] < 1e-9: return p[:1]
    n = max(2, int(math.ceil(s[-1] / step)) + 1); ss = np.linspace(0, s[-1], n)
    return np.stack([np.interp(ss, s, p[:, 0]), np.interp(ss, s, p[:, 1])], 1)

def wrap(a): return (a + np.pi) % (2 * np.pi) - np.pi

def metrics(ctx, pts):
    """dict of path metrics; pts = list of [x, y]"""
    q = resample(pts)
    if len(q) < 3: return None
    seg = np.hypot(*np.diff(q, axis=0).T); L = float(seg.sum())
    hd = np.arctan2(np.diff(q[:, 1]), np.diff(q[:, 0])); heading = float(np.abs(wrap(np.diff(hd))).sum())
    a = np.hypot(*(q[1:-1] - q[:-2]).T); b = np.hypot(*(q[2:] - q[1:-1]).T); c = np.hypot(*(q[2:] - q[:-2]).T)
    cross = np.abs((q[1:-1, 0] - q[:-2, 0]) * (q[2:, 1] - q[:-2, 1]) - (q[1:-1, 1] - q[:-2, 1]) * (q[2:, 0] - q[:-2, 0]))
    with np.errstate(divide='ignore', invalid='ignore'):
        kap = np.where(a * b * c > 1e-12, 2 * cross / (a * b * c), 0.0)
    ds = 0.5 * (seg[:-1] + seg[1:])
    cl = ctx.clearance(q[:, 0], q[:, 1]); rho = ctx.bilinear(ctx.rho, q[:, 0], q[:, 1]); dv = ctx.bilinear(ctx.dv, q[:, 0], q[:, 1])
    ds_pt = np.concatenate([[seg[0] / 2], 0.5 * (seg[:-1] + seg[1:]), [seg[-1] / 2]])
    m = dict(length=L, heading_change=heading, kappa_mean=float(kap.mean()), kappa_max=float(kap.max()),
             f_B=float((kap ** 2 * ds).sum()), kappa_viol_pct=float(100 * np.mean(kap > KAPPA_MAX)),
             clear_min=float(cl.min()), clear_mean=float(cl.mean()), f_V=float((rho * ds_pt).sum()),
             gvd_dist_mean=float(dv[rho > 1e-6].mean()) if np.any(rho > 1e-6) else float('nan'))
    # centring in the corridor (only if the path traverses it end to end)
    m['centre_mean'] = m['centre_max'] = float('nan'); m['corridor_traversed'] = False
    for name, c_ in ctx.regions['corridors'].items():
        P = np.array(c_['polygon']); x0, x1, y0, y1 = P[0, 0], P[1, 0], P[0, 1], P[2, 1]
        inside = (q[:, 0] >= x0) & (q[:, 0] <= x1) & (q[:, 1] >= y0) & (q[:, 1] <= y1)
        if inside.sum() >= 3:
            h = y1 - y0
            if q[inside, 1].min() <= y0 + 0.15 * h and q[inside, 1].max() >= y1 - 0.15 * h:
                cx = c_['centre_line'][0][0]; off = np.abs(q[inside, 0] - cx)
                m['centre_mean'], m['centre_max'], m['corridor_traversed'] = float(off.mean()), float(off.max()), True
    # detour ratio in open areas (first-to-last inside point)
    for name, c_ in ctx.regions['open_areas'].items():
        P = np.array(c_['polygon']); x0, x1, y0, y1 = P[0, 0], P[1, 0], P[0, 1], P[2, 1]
        idx = np.nonzero((q[:, 0] >= x0) & (q[:, 0] <= x1) & (q[:, 1] >= y0) & (q[:, 1] <= y1))[0]
        r = float('nan')
        if len(idx) >= 2:
            chord = float(np.hypot(*(q[idx[-1]] - q[idx[0]])))
            if chord >= 0.5: r = float(seg[idx[0]:idx[-1]].sum() / chord)
        m[f'detour_{name}'] = r
    return m
