#!/usr/bin/env python3
"""Summarise run_trials.py results.   analyze_trials.py RUN_DIR   (RUN_DIR holds dwb/ and/or emra/ sub-folders)

Per controller: success rate, time, path length, speed, ground-truth-map clearance of the driven track,
command rate / missed cycles, and (EMRA) controller timing. Prints a markdown report and writes
RUN_DIR/summary_by_goal.csv.
"""
import csv
import math
import os
import sys

import numpy as np
import yaml
from scipy import ndimage

MAP = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'maps', 'sim', 'agro_maze.yaml')
HALF_W = 0.1525           # chassis half width: a track point closer than this to a wall is a hit
CLOSE = 0.22


def load_edt():
    y = yaml.safe_load(open(MAP))
    pgm = os.path.join(os.path.dirname(MAP), y['image'])
    d = open(pgm, 'rb').read()
    hdr, rest = d.split(b'\n255\n', 1)
    nx, ny = map(int, hdr.split(b'\n')[1].split())
    img = np.frombuffer(rest, dtype=np.uint8).reshape(ny, nx)[::-1]          # row 0 = lowest y
    occ = img < 0.35 * 255
    edt = ndimage.distance_transform_edt(~occ) * y['resolution']
    return edt, y['origin'][0], y['origin'][1], y['resolution']


def rows(path):
    return list(csv.DictReader(open(path))) if os.path.exists(path) else []


def f(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return float('nan')


def main(run):
    edt, ox, oy, res = load_edt()
    out = []
    by_goal = []
    for ctrl in ('dwb', 'emra'):
        trials = rows(os.path.join(run, ctrl, 'trials.csv'))
        if not trials:
            continue
        for t in trials:
            tr = os.path.join(run, ctrl, 'tracks', t['trial'] + '.csv')
            clear = float('nan')
            if os.path.exists(tr):
                a = np.genfromtxt(tr, delimiter=',', skip_header=1)
                if a.ndim == 2 and len(a) > 2:
                    i = np.clip(((a[:, 1] - ox) / res).astype(int), 0, edt.shape[1] - 1)
                    j = np.clip(((a[:, 2] - oy) / res).astype(int), 0, edt.shape[0] - 1)
                    clear = float(edt[j, i].min())
                    t['_speed'] = float(np.mean(a[:, 4]))
                    t['_jerk'] = float(np.mean(np.abs(np.diff(a[:, 4])) + np.abs(np.diff(a[:, 5]))))
            t['_clear'] = clear
        n = len(trials)
        ok = [t for t in trials if t['status'] == 'SUCCEEDED']
        hits = [t for t in trials if f(t['_clear']) < HALF_W]
        close = [t for t in trials if HALF_W <= f(t['_clear']) < CLOSE]
        col = lambda k, s=ok: [f(t[k]) for t in s if not math.isnan(f(t.get(k)))]
        mean = lambda v: float(np.mean(v)) if len(v) else float('nan')
        med = lambda v: float(np.median(v)) if len(v) else float('nan')
        out.append(f'### {ctrl.upper()}  ({n} trials)')
        out.append(f'- success: **{len(ok)}/{n}** ({100 * len(ok) / n:.0f} %); statuses: ' +
                   ', '.join(f'{s}={sum(1 for t in trials if t["status"] == s)}' for s in sorted({t["status"] for t in trials})))
        out.append(f'- hits (track closer than {HALF_W} m to a wall in the true map): **{len(hits)}**; close calls (< {CLOSE} m): {len(close)}')
        out.append(f'- time of successful trials: mean {mean(col("duration_s")):.1f} s, median {med(col("duration_s")):.1f} s;'
                   f' path length mean {mean(col("path_len_m")):.1f} m; mean speed {mean([t["_speed"] for t in ok if "_speed" in t]):.3f} m/s')
        out.append(f'- min clearance over all trials: {np.nanmin([f(t["_clear"]) for t in trials]):.3f} m;'
                   f' median per-trial min clearance {med([f(t["_clear"]) for t in trials]):.3f} m')
        out.append(f'- command smoothness (mean |dv|+|dw| per 50 ms): {mean([t["_jerk"] for t in ok if "_jerk" in t]):.4f}')
        out.append(f'- /cmd_vel_nav rate: mean {mean(col("cmd_rate_hz", trials)):.2f} Hz, worst max-gap {max(col("cmd_gap_max_ms", trials) or [float("nan")]):.0f} ms,'
                   f' missed cycles (gap > 75 ms): mean {mean(col("cmd_missed_pct", trials)):.2f} %')
        out.append(f'- controller_server CPU: mean {mean(col("ctrl_cpu_pct", trials)):.0f} % of one core')
        if ctrl == 'emra':
            out.append(f'- EMRA cycle time (window copy + EDT + optimiser): median of medians {med(col("total_ms_p50", trials)):.2f} ms,'
                       f' worst p99 {max(col("total_ms_p99", trials) or [float("nan")]):.2f} ms; optimiser p99 worst {max(col("opt_ms_p99", trials) or [float("nan")]):.2f} ms;'
                       f' mean iterations {mean(col("iter_mean", trials)):.0f}')
        out.append('')
        for g in sorted({int(t['goal_id']) for t in trials}):
            s = [t for t in trials if int(t['goal_id']) == g]
            so = [t for t in s if t['status'] == 'SUCCEEDED']
            by_goal.append([ctrl, g, len(s), len(so), mean([f(t['duration_s']) for t in so]), mean([f(t['path_len_m']) for t in so]),
                            min(f(t['_clear']) for t in s)])
    with open(os.path.join(run, 'summary_by_goal.csv'), 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['controller', 'goal', 'trials', 'succeeded', 'mean_time_s', 'mean_path_m', 'min_clearance_m'])
        w.writerows(by_goal)
    out.append('| controller | goal | ok/trials | time s | path m | min clear m |')
    out.append('|---|---|---|---|---|---|')
    for r in by_goal:
        out.append(f'| {r[0]} | {r[1]} | {r[3]}/{r[2]} | {r[4]:.1f} | {r[5]:.1f} | {r[6]:.2f} |')
    print('\n'.join(out))


if __name__ == '__main__':
    main(sys.argv[1])
