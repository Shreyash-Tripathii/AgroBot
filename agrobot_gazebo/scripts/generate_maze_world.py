#!/usr/bin/env python3
"""Generates a large, complex Gazebo world with wide corridors, plus the exact occupancy map and goal list.

  worlds/agro_maze.sdf                       the world (walls, pillars, an open yard with crates / drums)
  ../agrobot_navigation/maps/sim/agro_maze.{pgm,yaml}   ground-truth map (no SLAM needed)
  config/agro_maze_goals.yaml                start / goal pairs (short, medium, long, through doors, loops)

Layout: a NX x NY lattice of cells (pitch --pitch m). A random spanning tree of passages plus extra openings
gives dead ends AND loops (several routes to a goal). Some openings are full gaps, some are 1.5 m doors.
A block of cells in the middle is an open yard with scattered obstacles; pillars sit in a few corridors.
Everything is seeded, so the result is reproducible.

  python3 generate_maze_world.py                # defaults: 16 x 11 cells of 2.4 m = 38.4 x 26.4 m
"""
import argparse
import math
import os
import random
from collections import deque

HERE = os.path.dirname(os.path.abspath(__file__))
WALL_T = 0.2          # wall thickness
WALL_H = 1.2          # taller than the lidar plane, shorter than anything that matters
RES = 0.05            # map resolution


def build(a):
    rnd = random.Random(a.seed)
    NX, NY, P = a.nx, a.ny, a.pitch
    # walls: H[j][i] = wall on the line y = j*P between cell (i, j-1) and (i, j); V[j][i] on x = i*P between (i-1, j), (i, j)
    H = [[True] * NX for _ in range(NY + 1)]
    V = [[True] * (NX + 1) for _ in range(NY)]
    door = set()          # ('H'|'V', j, i) openings kept as a 1.5 m doorway instead of a full gap

    def cells_of(kind, j, i):
        return ((i, j - 1), (i, j)) if kind == 'H' else ((i - 1, j), (i, j))

    # spanning tree by randomised DFS
    seen = {(0, 0)}
    stack = [(0, 0)]
    while stack:
        x, y = stack[-1]
        nb = []
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nx, ny = x + dx, y + dy
            if 0 <= nx < NX and 0 <= ny < NY and (nx, ny) not in seen:
                nb.append((nx, ny))
        if not nb:
            stack.pop()
            continue
        nx, ny = rnd.choice(nb)
        if nx != x:
            V[y][max(x, nx)] = False
        else:
            H[max(y, ny)][x] = False
        seen.add((nx, ny))
        stack.append((nx, ny))
    # open yard in the middle (all inner walls removed)
    yx0, yy0 = NX // 2 - 2, NY // 2 - 1
    yx1, yy1 = yx0 + 4, yy0 + 3          # cells [yx0, yx1) x [yy0, yy1)
    for j in range(yy0, yy1):
        for i in range(yx0 + 1, yx1):
            V[j][i] = False
    for j in range(yy0 + 1, yy1):
        for i in range(yx0, yx1):
            H[j][i] = False
    # extra openings -> loops
    inner = [('H', j, i) for j in range(1, NY) for i in range(NX) if H[j][i]] + \
            [('V', j, i) for j in range(NY) for i in range(1, NX) if V[j][i]]
    rnd.shuffle(inner)
    n_extra = int(a.loops * len(inner))
    for kind, j, i in inner[:n_extra]:
        if kind == 'H':
            H[j][i] = False
        else:
            V[j][i] = False
        if rnd.random() < a.door_prob:
            door.add((kind, j, i))
    # walls that stay as 1.5 m doorways: keep the wall but with a gap -> handled when emitting boxes
    boxes = []        # (cx, cy, sx, sy) axis aligned, metres
    cyl = []          # (cx, cy, r)

    def add_wall_run(x0, y0, x1, y1):
        # centre-line from (x0,y0) to (x1,y1), axis aligned
        if abs(y1 - y0) < 1e-9:
            boxes.append(((x0 + x1) / 2, y0, abs(x1 - x0) + WALL_T, WALL_T))
        else:
            boxes.append((x0, (y0 + y1) / 2, WALL_T, abs(y1 - y0) + WALL_T))

    def emit_line(states, fixed, horizontal):
        """states[k]: 0 open, 1 wall, 2 door for the k-th cell along the line; wall runs are merged."""
        k = 0
        n = len(states)
        while k < n:
            if states[k] == 1:
                k0 = k
                while k < n and states[k] == 1:
                    k += 1
                run = (k0 * P, k * P)
                add_wall_run(run[0], fixed, run[1], fixed) if horizontal else add_wall_run(fixed, run[0], fixed, run[1])
            elif states[k] == 2:
                c = (k + 0.5) * P
                g = a.door_w / 2
                if horizontal:
                    add_wall_run(k * P, fixed, c - g, fixed)
                    add_wall_run(c + g, fixed, (k + 1) * P, fixed)
                else:
                    add_wall_run(fixed, k * P, fixed, c - g)
                    add_wall_run(fixed, c + g, fixed, (k + 1) * P)
                k += 1
            else:
                k += 1

    for j in range(NY + 1):
        emit_line([1 if H[j][i] else (2 if ('H', j, i) in door else 0) for i in range(NX)], j * P, True)
    for i in range(NX + 1):
        emit_line([1 if V[j][i] else (2 if ('V', j, i) in door else 0) for j in range(NY)], i * P, False)

    # ---- graph over cells (passage = no wall, or a door gap) ----
    def passable(x, y, dx, dy):
        nx, ny = x + dx, y + dy
        if not (0 <= nx < NX and 0 <= ny < NY):
            return False
        if dx:
            i = max(x, nx)
            return (not V[y][i]) or (('V', y, i) in door)
        j = max(y, ny)
        return (not H[j][x]) or (('H', j, x) in door)

    def bfs(src):
        d = {src: 0}
        prev = {}
        q = deque([src])
        while q:
            c = q.popleft()
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                if passable(c[0], c[1], dx, dy):
                    n = (c[0] + dx, c[1] + dy)
                    if n not in d:
                        d[n] = d[c] + 1
                        prev[n] = c
                        q.append(n)
        return d, prev

    # ---- goals ----
    allc = [(x, y) for x in range(NX) for y in range(NY)]
    yard = {(x, y) for x in range(yx0, yx1) for y in range(yy0, yy1)}
    pairs = []

    def center(c):
        return ((c[0] + 0.5) * P, (c[1] + 0.5) * P)

    def heading(c0, c1):
        return math.atan2(c1[1] - c0[1], c1[0] - c0[0])

    bands = [(3, 6), (3, 6), (7, 12), (7, 12), (7, 12), (13, 22), (13, 22), (13, 22), (23, 40), (23, 40), (23, 60), (23, 60)]
    used = set()
    tries = 0
    while len(pairs) < len(bands) and tries < 5000:
        tries += 1
        s = rnd.choice(allc)
        d, prev = bfs(s)
        lo, hi = bands[len(pairs)]
        cand = [c for c, v in d.items() if lo <= v <= hi and c not in yard and s not in yard]
        if not cand:
            continue
        g = rnd.choice(cand)
        if (s, g) in used:
            continue
        used.add((s, g))
        path = [g]
        while path[-1] != s:
            path.append(prev[path[-1]])
        path.reverse()
        sy = heading(path[0], path[1])
        gy = heading(path[-2], path[-1])
        pairs.append({'id': len(pairs), 'cells': len(path) - 1, 'start': [*center(s), sy], 'goal': [*center(g), gy]})
    keep_clear = {tuple(p['start'][:2]) for p in pairs} | {tuple(p['goal'][:2]) for p in pairs}

    # ---- pillars in some corridor cells, crates / drums in the yard ----
    for (x, y) in allc:
        if (x, y) in yard:
            continue
        cx, cy = center((x, y))
        if (cx, cy) in keep_clear or rnd.random() > a.pillar_prob:
            continue
        s = rnd.uniform(0.35, 0.6)
        ox, oy = rnd.uniform(-0.3, 0.3), rnd.uniform(-0.3, 0.3)
        if rnd.random() < 0.5:
            boxes.append((cx + ox, cy + oy, s, s))
        else:
            cyl.append((cx + ox, cy + oy, s / 2))
    placed = []
    x0, x1, y0, y1 = yx0 * P + 1.0, yx1 * P - 1.0, yy0 * P + 1.0, yy1 * P - 1.0
    for _ in range(400):
        if len(placed) >= a.yard_objects:
            break
        x, y = rnd.uniform(x0, x1), rnd.uniform(y0, y1)
        r = rnd.uniform(0.25, 0.45)
        if any(math.hypot(x - px, y - py) < r + pr + 1.4 for px, py, pr in placed):
            continue
        if any(abs(x - kx) < 1.2 and abs(y - ky) < 1.2 for kx, ky in keep_clear):
            continue
        placed.append((x, y, r))
        if rnd.random() < 0.5:
            boxes.append((x, y, 2 * r, 2 * r))
        else:
            cyl.append((x, y, r))
    return dict(boxes=boxes, cyl=cyl, pairs=pairs, W=NX * P, Hh=NY * P, yard=(yx0 * P, yy0 * P, yx1 * P, yy1 * P))


SDF_HEAD = """<?xml version="1.0"?>
<!-- GENERATED by scripts/generate_maze_world.py ({args}). Do not edit by hand. -->
<sdf version="1.9">
  <world name="agro_maze">
    <physics name="1ms" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <gravity>0 0 -9.81</gravity>
    <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.62 0.78 0.92 1</background><shadows>false</shadows></scene>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows><pose>0 0 20 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse><direction>-0.4 0.25 -0.9</direction>
    </light>
    <model name="ground"><static>true</static><link name="link">
      <collision name="c"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
      <visual name="v"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
        <material><ambient>0.45 0.45 0.45 1</ambient><diffuse>0.45 0.45 0.45 1</diffuse></material></visual>
    </link></model>
"""


def write_sdf(path, w, args):
    out = [SDF_HEAD.format(args=' '.join(f'{k}={v}' for k, v in sorted(vars(args).items())))]
    out.append('    <model name="maze"><static>true</static><link name="link">\n')
    for n, (cx, cy, sx, sy) in enumerate(w['boxes']):
        col = '0.75 0.72 0.65 1'
        out.append(f'      <collision name="b{n}"><pose>{cx:.3f} {cy:.3f} {WALL_H/2:.3f} 0 0 0</pose><geometry><box><size>{sx:.3f} {sy:.3f} {WALL_H}</size></box></geometry></collision>\n')
        out.append(f'      <visual name="b{n}"><pose>{cx:.3f} {cy:.3f} {WALL_H/2:.3f} 0 0 0</pose><geometry><box><size>{sx:.3f} {sy:.3f} {WALL_H}</size></box></geometry><material><ambient>{col}</ambient><diffuse>{col}</diffuse></material></visual>\n')
    for n, (cx, cy, r) in enumerate(w['cyl']):
        out.append(f'      <collision name="c{n}"><pose>{cx:.3f} {cy:.3f} {WALL_H/2:.3f} 0 0 0</pose><geometry><cylinder><radius>{r:.3f}</radius><length>{WALL_H}</length></cylinder></geometry></collision>\n')
        out.append(f'      <visual name="c{n}"><pose>{cx:.3f} {cy:.3f} {WALL_H/2:.3f} 0 0 0</pose><geometry><cylinder><radius>{r:.3f}</radius><length>{WALL_H}</length></cylinder></geometry><material><ambient>0.7 0.35 0.2 1</ambient><diffuse>0.7 0.35 0.2 1</diffuse></material></visual>\n')
    out.append('    </link></model>\n  </world>\n</sdf>\n')
    with open(path, 'w') as f:
        f.write(''.join(out))


def write_map(pgm, yaml_path, w):
    W, Hh = w['W'], w['Hh']
    org = -WALL_T / 2                              # map origin (lower-left corner), both axes
    nx, ny = int(math.ceil((W + WALL_T) / RES)), int(math.ceil((Hh + WALL_T) / RES))
    img = bytearray([254]) * (nx * ny)            # free

    def fill(x0, y0, x1, y1):
        i0, i1 = max(0, int(math.floor((x0 - org) / RES + 1e-6))), min(nx - 1, int(math.ceil((x1 - org) / RES - 1e-6)) - 1)
        j0, j1 = max(0, int(math.floor((y0 - org) / RES + 1e-6))), min(ny - 1, int(math.ceil((y1 - org) / RES - 1e-6)) - 1)
        for j in range(j0, j1 + 1):
            row = (ny - 1 - j) * nx                 # image row 0 = top = highest y
            for i in range(i0, i1 + 1):
                img[row + i] = 0

    for cx, cy, sx, sy in w['boxes']:
        fill(cx - sx / 2, cy - sy / 2, cx + sx / 2, cy + sy / 2)
    for cx, cy, r in w['cyl']:
        for j in range(int((cy - r - org) / RES) - 1, int((cy + r - org) / RES) + 2):
            for i in range(int((cx - r - org) / RES) - 1, int((cx + r - org) / RES) + 2):
                if 0 <= i < nx and 0 <= j < ny and math.hypot(org + (i + 0.5) * RES - cx, org + (j + 0.5) * RES - cy) <= r:
                    img[(ny - 1 - j) * nx + i] = 0
    with open(pgm, 'wb') as f:
        f.write(f'P5\n{nx} {ny}\n255\n'.encode())
        f.write(bytes(img))
    name = os.path.basename(pgm)
    with open(yaml_path, 'w') as f:
        f.write(f'image: {name}\nmode: trinary\nresolution: {RES:.6f}\norigin: [{-WALL_T / 2:.6f}, {-WALL_T / 2:.6f}, 0.000000]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')


def write_goals(path, w, args):
    with open(path, 'w') as f:
        f.write('# GENERATED by scripts/generate_maze_world.py. Poses are in the world / map frame (m, rad).\n')
        f.write(f'# arena {w["W"]:.1f} x {w["Hh"]:.1f} m, seed {args.seed}\n')
        f.write('goals:\n')
        for p in w['pairs']:
            f.write(f'  - id: {p["id"]}\n    cells: {p["cells"]}      # shortest route in lattice cells\n')
            f.write(f'    start: [{p["start"][0]:.3f}, {p["start"][1]:.3f}, {p["start"][2]:.4f}]\n')
            f.write(f'    goal: [{p["goal"][0]:.3f}, {p["goal"][1]:.3f}, {p["goal"][2]:.4f}]\n')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--seed', type=int, default=11)
    ap.add_argument('--nx', type=int, default=16)
    ap.add_argument('--ny', type=int, default=11)
    ap.add_argument('--pitch', type=float, default=2.4, help='cell pitch = corridor width + wall thickness')
    ap.add_argument('--loops', type=float, default=0.18, help='fraction of inner walls opened (loops)')
    ap.add_argument('--door-prob', type=float, default=0.3, help='share of those openings that are 1.5 m doors')
    ap.add_argument('--door-w', type=float, default=1.5)
    ap.add_argument('--pillar-prob', type=float, default=0.2)
    ap.add_argument('--yard-objects', type=int, default=10)
    ap.add_argument('--world', default=os.path.join(HERE, '..', 'worlds', 'agro_maze.sdf'))
    ap.add_argument('--map-dir', default=os.path.join(HERE, '..', '..', 'agrobot_navigation', 'maps', 'sim'))
    ap.add_argument('--goals', default=os.path.join(HERE, '..', 'config', 'agro_maze_goals.yaml'))
    a = ap.parse_args()
    w = build(a)
    write_sdf(a.world, w, a)
    write_map(os.path.join(a.map_dir, 'agro_maze.pgm'), os.path.join(a.map_dir, 'agro_maze.yaml'), w)
    write_goals(a.goals, w, a)
    print(f'world: {len(w["boxes"])} boxes, {len(w["cyl"])} cylinders, {len(w["pairs"])} goal pairs; '
          f'arena {w["W"]:.1f} x {w["Hh"]:.1f} m')


if __name__ == '__main__':
    main()
