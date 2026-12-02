"""Arenas as axis-aligned boxes: loading, variants, rasterised maps, free-space sampling, footprint gap, ray casting."""
import csv
import math
import os

import numpy as np
import yaml

PKG = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
ENVS = os.path.join(PKG, 'envs')
FOOT_L, FOOT_W = 0.345, 0.305
LIDAR_IN_BASE = (0.1, 0.0, 0.0)          # lidar_link in base_footprint (URDF)
BOX_H = 0.6

# variant name -> (base env, description)
VARIANTS = {
    'A': ('A', 'Env A as mapped'),
    'B': ('B', 'Env B as mapped'),
    'A2': ('A2', 'Env A scaled x2: arena of the controller blocks C1 / C2'),
    'B2': ('B2', 'Env B scaled x2: arena of the controller blocks C1 / C2'),
    'A_noise3': ('A', 'Env A, LiDAR noise x3 (extra noise added to /scan, world unchanged)'),
    'A_moved': ('A', 'Env A, the central L block moved 0.20 m in -y (map unchanged)'),
    'A_unmapped': ('A', 'Env A with 3 unmapped 0.20 m boxes (map unchanged)'),
    'Sym': ('Sym', 'Env A rearranged with 180 deg rotational symmetry (new world and map)'),
}
SIM_LIDAR_STDDEV = 0.01
L_BLOCK_A = (1.274, 2.524, 0.976, 1.926)     # regions.yaml, Env A
UNMAPPED_BOXES_A = [(0.90, 0.30), (3.05, 2.35), (0.55, 2.05)]   # centres, fixed
UNMAPPED_SIZE = 0.20


def load_blocks_csv(path):
    rows = list(csv.DictReader(open(path)))
    assert all(abs(float(r['yaw_deg'])) < 1e-6 for r in rows), 'only axis-aligned blocks are supported'
    return np.array([[float(r['x_m']), float(r['y_m']), float(r['length_m']), float(r['width_m'])] for r in rows])


def blocks_of(variant):
    """Blocks of the WORLD (what the lidar sees and what the robot can hit)."""
    if variant == 'Sym':
        return sym_blocks()
    base = VARIANTS[variant][0]
    b = load_blocks_csv(os.path.join(ENVS, f'env_{base}', 'blocks.csv'))
    if variant == 'A_moved':
        x0, x1, y0, y1 = L_BLOCK_A
        m = (b[:, 0] > x0) & (b[:, 0] < x1) & (b[:, 1] > y0) & (b[:, 1] < y1)
        b = b.copy()
        b[m, 1] -= 0.20
    if variant == 'A_unmapped':
        b = np.vstack([b, [[x, y, UNMAPPED_SIZE, UNMAPPED_SIZE] for x, y in UNMAPPED_BOXES_A]])
    return b


def sym_blocks():
    a = load_blocks_csv(os.path.join(ENVS, 'env_A', 'blocks.csv'))
    x0, x1, y0, y1, t = -1.40, 3.60, -0.40, 2.90, 0.05
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    walls = [[cx, y0, x1 - x0 + t, t], [cx, y1, x1 - x0 + t, t], [x0, cy, t, y1 - y0 + t], [x1, cy, t, y1 - y0 + t]]
    bx0, bx1, by0, by1 = L_BLOCK_A
    m = (a[:, 0] > bx0) & (a[:, 0] < bx1) & (a[:, 1] > by0) & (a[:, 1] < by1)
    inner = a[m]
    rot = inner.copy()
    rot[:, 0], rot[:, 1] = 2 * cx - inner[:, 0], 2 * cy - inner[:, 1]
    return np.vstack([walls, inner, rot])


def env_dir(env):
    return os.path.join(ENVS, f'env_{env}')


def map_yaml_of(variant):
    """The map the robot is GIVEN (variants of Env A keep the Env A map)."""
    base = VARIANTS[variant][0]
    return os.path.join(env_dir(base), 'map_real.yaml')


class Map:
    def __init__(self, yaml_path):
        y = yaml.safe_load(open(yaml_path))
        self.pgm = os.path.join(os.path.dirname(yaml_path), y['image'])
        self.res = float(y['resolution'])
        self.ox, self.oy = float(y['origin'][0]), float(y['origin'][1])
        d = open(self.pgm, 'rb').read()
        tok, i = [], 0
        while len(tok) < 4:                      # P5, width, height, maxval (comments allowed)
            while d[i:i + 1].isspace():
                i += 1
            if d[i:i + 1] == b'#':
                i = d.index(b'\n', i) + 1
                continue
            j = i
            while not d[j:j + 1].isspace():
                j += 1
            tok.append(d[i:j])
            i = j
        self.w, self.h = int(tok[1]), int(tok[2])
        img = np.frombuffer(d[i + 1:i + 1 + self.w * self.h], dtype=np.uint8).reshape(self.h, self.w)[::-1]
        occ = (255.0 - img) / 255.0
        self.occupied = occ >= float(y.get('occupied_thresh', 0.65))
        self.free = occ <= float(y.get('free_thresh', 0.25))
        self.yaml = yaml_path


def rasterise(blocks, res=0.05, margin=0.3):
    """Occupancy (bool, row 0 = lowest y) of a block world; returns (occ, ox, oy)."""
    lo = (blocks[:, :2] - blocks[:, 2:] / 2).min(0) - margin
    hi = (blocks[:, :2] + blocks[:, 2:] / 2).max(0) + margin
    w, h = (np.ceil((hi - lo) / res)).astype(int)
    xs = lo[0] + (np.arange(w) + 0.5) * res
    ys = lo[1] + (np.arange(h) + 0.5) * res
    occ = np.zeros((h, w), bool)
    for x, y, l, wd in blocks:
        occ |= (np.abs(ys[:, None] - y) <= max(wd, res) / 2) & (np.abs(xs[None, :] - x) <= max(l, res) / 2)
    return occ, float(lo[0]), float(lo[1])


def write_map(blocks, dirname, res=0.05):
    occ, ox, oy = rasterise(blocks, res)
    img = np.where(occ, 0, 254).astype(np.uint8)[::-1]
    os.makedirs(dirname, exist_ok=True)
    with open(os.path.join(dirname, 'map_real.pgm'), 'wb') as f:
        f.write(f'P5\n{occ.shape[1]} {occ.shape[0]}\n255\n'.encode() + img.tobytes())
    with open(os.path.join(dirname, 'map_real.yaml'), 'w') as f:
        f.write(f'image: map_real.pgm\nmode: trinary\nresolution: {res}\norigin: [{ox:.6f}, {oy:.6f}, 0.0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')


def dist_to_boxes(pts, blocks):
    """Euclidean distance of every point (N x 2) to the nearest box (0 inside)."""
    pts = np.atleast_2d(pts)
    d = np.abs(pts[:, None, :] - blocks[None, :, :2]) - blocks[None, :, 2:] / 2
    return np.sqrt((np.maximum(d, 0) ** 2).sum(2)).min(1)


def footprint_gap(poses, blocks):
    """Smallest separation (m) between the robot rectangle at each pose (N x 3) and any box.
    Separating-axis test; <= 0 means contact. Returns an array of length N."""
    poses = np.atleast_2d(poses)
    hl, hw = FOOT_L / 2, FOOT_W / 2
    c, s = np.cos(poses[:, 2]), np.sin(poses[:, 2])
    d = blocks[None, :, :2] - poses[:, None, :2]                         # N x B x 2
    sep = np.full((len(poses), len(blocks)), -np.inf)
    one, zero = np.ones_like(c), np.zeros_like(c)
    for ax, ay in ((one, zero), (zero, one), (c, s), (-s, c)):
        r_robot = hl * np.abs(ax * c + ay * s) + hw * np.abs(-ax * s + ay * c)
        r_box = 0.5 * blocks[None, :, 2] * np.abs(ax)[:, None] + 0.5 * blocks[None, :, 3] * np.abs(ay)[:, None]
        sep = np.maximum(sep, np.abs(d[:, :, 0] * ax[:, None] + d[:, :, 1] * ay[:, None]) - r_robot[:, None] - r_box)
    return sep.min(1)


def circle_gap(poses, circles):
    """Separation between the robot rectangle at pose i and circle i (cx, cy, r)."""
    poses, circles = np.atleast_2d(poses), np.atleast_2d(circles)
    c, s = np.cos(poses[:, 2]), np.sin(poses[:, 2])
    dx, dy = circles[:, 0] - poses[:, 0], circles[:, 1] - poses[:, 1]
    lx, ly = c * dx + s * dy, -s * dx + c * dy
    qx, qy = np.maximum(np.abs(lx) - FOOT_L / 2, 0), np.maximum(np.abs(ly) - FOOT_W / 2, 0)
    return np.hypot(qx, qy) - circles[:, 2]


def reachable_free(variant, clearance=0.30, res=0.05, seed_point=None):
    """Cell centres inside the arena (connected to the q1 start) with at least `clearance` to every block."""
    from scipy import ndimage
    blocks = blocks_of(variant)
    occ, ox, oy = rasterise(blocks, res)
    ys, xs = np.mgrid[0:occ.shape[0], 0:occ.shape[1]]
    pts = np.c_[ox + (xs.ravel() + 0.5) * res, oy + (ys.ravel() + 0.5) * res]
    d = dist_to_boxes(pts, blocks).reshape(occ.shape)
    lab, _ = ndimage.label(d >= clearance)
    if seed_point is None:
        seed_point = queries('A' if VARIANTS[variant][0] == 'Sym' else VARIANTS[variant][0])['q1']['start'][:2]
        if variant == 'Sym':
            seed_point = (-0.9, 2.4)
    i, j = int((seed_point[0] - ox) / res), int((seed_point[1] - oy) / res)
    k = lab[j, i]
    if k == 0:                                              # seed too close to a wall: take the largest region
        k = np.argmax(np.bincount(lab.ravel())[1:]) + 1
    sel = (lab == k).ravel()
    return pts[sel]


def sample_poses(variant, n, seed, clearance=0.30, res=0.05):
    pts = reachable_free(variant, clearance, res)
    rng = np.random.default_rng(seed)
    out = []
    for i in rng.choice(len(pts), size=n, replace=len(pts) < n):
        jx, jy = rng.uniform(-res / 2, res / 2, 2)
        out.append([round(float(pts[i, 0] + jx), 3), round(float(pts[i, 1] + jy), 3),
                    round(float(rng.uniform(-math.pi, math.pi)), 4)])
    return out


def queries(env):
    return yaml.safe_load(open(os.path.join(env_dir(env), 'queries.yaml')))


def raycast(pose, blocks, n=360, angle_min=-math.pi, angle_max=math.pi, rmin=0.15, rmax=12.0, circles=()):
    """Ideal 2-D lidar scan from the lidar of a robot at `pose` (slab test against boxes, circle test)."""
    x, y, th = pose
    lx = x + LIDAR_IN_BASE[0] * math.cos(th)
    ly = y + LIDAR_IN_BASE[0] * math.sin(th)
    inc = (angle_max - angle_min) / (n - 1)
    a = th + angle_min + inc * np.arange(n)
    dx, dy = np.cos(a), np.sin(a)
    dx = np.where(np.abs(dx) < 1e-9, 1e-9, dx)
    dy = np.where(np.abs(dy) < 1e-9, 1e-9, dy)
    lo, hi = blocks[:, :2] - blocks[:, 2:] / 2, blocks[:, :2] + blocks[:, 2:] / 2
    tx0, tx1 = (lo[None, :, 0] - lx) / dx[:, None], (hi[None, :, 0] - lx) / dx[:, None]
    ty0, ty1 = (lo[None, :, 1] - ly) / dy[:, None], (hi[None, :, 1] - ly) / dy[:, None]
    tn = np.maximum(np.minimum(tx0, tx1), np.minimum(ty0, ty1))
    tf = np.minimum(np.maximum(tx0, tx1), np.maximum(ty0, ty1))
    t = np.where((tf >= tn) & (tf > 0), np.maximum(tn, 0), np.inf).min(1)
    for cx, cy, r in circles:
        ox, oy = lx - cx, ly - cy
        b = ox * dx + oy * dy
        disc = b * b - (ox * ox + oy * oy - r * r)
        tc = np.where(disc >= 0, -b - np.sqrt(np.maximum(disc, 0)), np.inf)
        t = np.minimum(t, np.where(tc > 0, tc, np.inf))
    return np.where((t >= rmin) & (t <= rmax), t, np.inf), angle_min, inc
