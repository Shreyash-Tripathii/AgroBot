#!/usr/bin/env python3
"""Read S1-S3 / G1-G3 markers from the RViz screenshots -> env_X/queries.yaml (map frame)."""
import json, math, yaml, numpy as np
from PIL import Image
from scipy import ndimage
import sys; sys.path.insert(0, '/home/shreyash/emra_results/scripts/common')
from register_png import load

REG = json.load(open('/home/shreyash/emra_results/scripts/common/png_registration.json'))
# rough marker positions (pixels) read by eye; each is snapped to the nearest detected component
HINT = {'A': {'S1': (1200, 152), 'S2': (1180, 779), 'S3': (600, 779), 'G1': (160, 767), 'G2': (400, 367), 'G3': (820, 479)},
        'B': {'S1': (360, 460), 'S2': (1200, 799), 'S3': (380, 160), 'G1': (1212, 500), 'G2': (860, 471), 'G3': (760, 800)}}
REAL = {'q1'}

def comps(mask):
    lab, n = ndimage.label(mask)
    return [(np.argwhere(lab == i + 1).mean(axis=0)[::-1], (lab == i + 1)) for i in range(n)]

def snap(cs, hint, minarea=300):
    best = min((c for c in cs if c[1].sum() > minarea), key=lambda c: np.hypot(*(c[0] - hint)))
    return best

out_all = {}
for env in 'AB':
    y, pgm, occ, im = load(env)
    r, g, b = im[..., 0], im[..., 1], im[..., 2]
    green = (abs(r - 30) < 25) & (abs(g - 160) < 30) & (abs(b - 60) < 30)
    red = (abs(r - 220) < 25) & (abs(g - 40) < 30) & (abs(b - 40) < 30)
    filled = ndimage.binary_fill_holes(ndimage.binary_closing(green, structure=np.ones((13, 13))))
    opened = ndimage.binary_opening(filled, structure=np.ones((17, 17)))
    gc, rc = comps(opened), comps(red)
    reg = REG[env]; res = y['resolution']; ox, oy = y['origin'][:2]; H = occ.shape[0]
    def to_map(u, v):
        return ox + (u - reg['u0']) / reg['sx'] * res, oy + (H - (v - reg['v0']) / reg['sy']) * res
    q = {}
    for k in (1, 2, 3):
        s, _ = snap(gc, HINT[env][f'S{k}']); gl, _ = snap(rc, HINT[env][f'G{k}'])
        # heading: arrow = green pixels near the circle that the opening removed
        near = filled & ~opened & (np.hypot(*np.meshgrid(np.arange(im.shape[1]) - s[0], np.arange(im.shape[0]) - s[1])) < 60)
        ay, ax = np.argwhere(near).mean(axis=0)
        yaw_img = math.atan2(-(ay - s[1]), ax - s[0])        # image y points down
        yaw = round(yaw_img / (math.pi / 2)) * (math.pi / 2)    # arrows are axis-aligned
        sx_, sy_ = map(float, to_map(*s)); gx_, gy_ = map(float, to_map(*gl))
        q[f'q{k}'] = {'start': [round(sx_, 3), round(sy_, 3), round(float(yaw), 4)],
                      'goal': [round(gx_, 3), round(gy_, 3), 0.0], 'real_robot': k == 1}
        print(env, f'q{k}', 'S', q[f'q{k}']['start'], 'G', q[f'q{k}']['goal'], f'(arrow {math.degrees(yaw_img):.0f} deg)')
    yaml.safe_dump(q, open(f'/home/shreyash/emra_results/env_{env}/queries.yaml', 'w'), default_flow_style=None, sort_keys=True)
