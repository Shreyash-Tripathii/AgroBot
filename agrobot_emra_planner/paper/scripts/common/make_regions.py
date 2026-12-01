#!/usr/bin/env python3
"""env_X/regions.yaml: corridor polygons + centre lines and open-area polygons (map_real frame), derived from the map."""
import numpy as np, yaml, sys
sys.path.insert(0, '/home/shreyash/emra_results/scripts/common')
from map_geometry import load
from scipy import ndimage

def block_bbox(m, min_area=0.08):
    lab, n = ndimage.label(m['holes']); out = []
    for i in range(1, n + 1):
        rr, cc = np.nonzero(lab == i)
        if len(rr) * m['res'] ** 2 < min_area: continue
        out.append((m['ox'] + cc.min() * m['res'], m['ox'] + (cc.max() + 1) * m['res'], m['oy'] + rr.min() * m['res'], m['oy'] + (rr.max() + 1) * m['res']))
    return out

def right_wall_x(m, y0, y1):
    """median x of the first obstacle met when scanning from the right edge of the arena leftwards (inner face of the right wall)"""
    xs = []
    for y in np.arange(y0, y1, m['res']):
        r = int((y - m['oy']) / m['res']); row = m['occ'][r]; c = np.nonzero(row)[0]
        if len(c): xs.append(m['ox'] + c.max() * m['res'])
    return float(np.median(xs))

def poly(x0, x1, y0, y1):
    x0, x1, y0, y1 = map(float, (x0, x1, y0, y1))
    return [[round(x0, 3), round(y0, 3)], [round(x1, 3), round(y0, 3)], [round(x1, 3), round(y1, 3)], [round(x0, 3), round(y1, 3)]]

out = {}
mA, mB = load('A'), load('B')
# Env A: L-block (largest enclosed), corridor between its right face and the right wall
bA = max(block_bbox(mA), key=lambda b: (b[1] - b[0]) * (b[3] - b[2]))
xw = right_wall_x(mA, bA[2], bA[3]); m_ = 0.0
cx = float(0.5 * (bA[1] + xw)); xw = float(xw)
out['A'] = {
    'corridors': {'A_right_gap': {'polygon': poly(bA[1], xw, bA[2], bA[3]), 'centre_line': [[round(cx, 3), round(float(bA[2]), 3)], [round(cx, 3), round(float(bA[3]), 3)]],
                                  'width_m': round(float(xw - bA[1]), 3), 'note': 'between the L-block and the right wall'}},
    'open_areas': {'A_bottom': {'polygon': poly(0.6, 3.4, -0.30, 0.90), 'note': 'open floor at the bottom, right of the C arm, below the L-block'}},
    'blocks': {'L_block_bbox': [round(float(v), 3) for v in bA]},
}
# Env B: thick block behind the U (the tall narrow enclosed block), corridor between it and the right wall
bB = max(block_bbox(mB), key=lambda b: b[3] - b[2])
xw = right_wall_x(mB, bB[2], bB[3]); cx = float(0.5 * (bB[1] + xw)); xw = float(xw)
out['B'] = {
    'corridors': {'B_right_corridor': {'polygon': poly(bB[1], xw, bB[2], bB[3]), 'centre_line': [[round(cx, 3), round(float(bB[2]), 3)], [round(cx, 3), round(float(bB[3]), 3)]],
                                       'width_m': round(float(xw - bB[1]), 3), 'note': 'between the thick block behind the U and the right wall'}},
    'open_areas': {'B_bottom': {'polygon': poly(-0.9, 3.2, -0.30, 0.30), 'note': 'open floor below the U and the small block'},
                   'B_top': {'polygon': poly(-0.8, 3.2, 2.05, 2.75), 'note': 'open floor above the U and the small block'}},
    'blocks': {'thick_block_bbox': [round(float(v), 3) for v in bB]},
}
for e in 'AB':
    yaml.safe_dump(out[e], open(f'/home/shreyash/emra_results/env_{e}/regions.yaml', 'w'), sort_keys=False, default_flow_style=None)
    for k, v in out[e]['corridors'].items(): print(e, k, 'width', v['width_m'], 'centre x', v['centre_line'][0][0], 'polygon', v['polygon'][0], v['polygon'][2])
    # sanity: region polygons are free space
    m = mA if e == 'A' else mB
    for grp in ('corridors', 'open_areas'):
        for k, v in out[e][grp].items():
            P = np.array(v['polygon']); xs = np.arange(P[0, 0], P[1, 0], 0.05); ys = np.arange(P[0, 1], P[2, 1], 0.05)
            fr = np.mean([m['free'][int((y - m['oy']) / m['res']), int((x - m['ox']) / m['res'])] for x in xs for y in ys])
            print(f'   {k}: {100*fr:.0f}% of the polygon is free space')
