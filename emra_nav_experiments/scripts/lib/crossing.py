"""The moving obstacle of block C2: where the cylinder crosses the robot's reference path. Pure geometry, no ROS.

Rule (fixed before any controller was run in these arenas): the cylinder approaches at 60-120 degrees to the path, never
overlaps a wall, is in the robot's line of sight for its whole approach of WARN_S seconds, arrives at the crossing
together with a robot that keeps V_MAX, and goes on at least EXIT_MIN beyond the path before it is removed. The path in
front of the crossing must be nearly straight (so that the timing holds). Of all such crossings the one nearest to
halfway along the path is taken, then the most perpendicular one.
"""
import math

import numpy as np

from lib import configs, geom, metrics, worlds

WARN_S = 6.0
EXIT_MIN, EXIT_MAX = 0.8, 1.5
MAX_TURN = math.radians(45.0)
WALL_GAP = 0.02


def free_run(x, n, blocks, limit):
    """How far a cylinder can travel from x in direction n without touching a block (<= limit)."""
    d = np.arange(0.0, limit + 1e-9, 0.02)
    hit = geom.dist_to_boxes(x + d[:, None] * n, blocks) < worlds.OBSTACLE_RADIUS + WALL_GAP
    return float(d[-1] if not hit.any() else max(d[hit.argmax()] - 0.02, 0.0))


def in_sight(a, b, blocks):
    return bool(geom.dist_to_boxes(a + np.linspace(0.0, 1.0, 120)[:, None] * (b - a), blocks).min() > 0.005)


def arc(path):
    p = metrics.resample(np.array(path, dtype=float), 0.05)
    return p, np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])


def choose(ref_path, blocks, warn=WARN_S, v=configs.V_MAX, u=worlds.OBSTACLE_SPEED):
    """-> dict(cross, start, end, s_cross, s_trigger, angle_deg, frac) or ValueError when no crossing satisfies the rule."""
    path, s = arc(ref_path)
    lead, run = v * warn, u * warn
    heading = np.unwrap(np.arctan2(*np.diff(path, axis=0).T[::-1]))
    found = []
    for i in range(3, len(path) - 4):
        if s[i] < lead + 0.5 or s[i] > s[-1] - 1.0:
            continue
        before = heading[np.searchsorted(s, s[i] - lead):i]
        if before.max() - before.min() > MAX_TURN:
            continue
        t = path[i + 3] - path[i - 3]
        a0 = math.atan2(t[1], t[0])
        for rel in (60, 75, 90, 105, 120, 240, 255, 270, 285, 300):
            n = np.array([math.cos(a0 + math.radians(rel)), math.sin(a0 + math.radians(rel))])   # crossing -> start
            if free_run(path[i], n, blocks, run) < run - 1e-6:
                continue
            beyond = free_run(path[i], -n, blocks, EXIT_MAX)
            if beyond < EXIT_MIN:
                continue
            if not all(in_sight(path[np.searchsorted(s, s[i] - v * tb)], path[i] + u * tb * n, blocks)
                       for tb in np.arange(0.0, warn + 1e-9, 0.2)):
                continue
            key = (round(abs(s[i] / s[-1] - 0.5), 3), round(abs(math.cos(math.radians(rel))), 3), rel)
            found.append((key, i, rel, n, beyond))
    if not found:
        raise ValueError('no crossing satisfies the rule')
    _, i, rel, n, beyond = min(found, key=lambda f: f[0])
    r4 = lambda p: [round(float(p[0]), 4), round(float(p[1]), 4)]
    return dict(cross=r4(path[i]), start=r4(path[i] + run * n), end=r4(path[i] - beyond * n), s_cross=round(float(s[i]), 3),
                s_trigger=round(float(s[i] - lead), 3), angle_deg=int(min(rel, 360 - rel)), frac=round(float(s[i] / s[-1]), 3))
