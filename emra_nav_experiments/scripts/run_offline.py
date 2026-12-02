#!/usr/bin/env python3
"""Offline localization on the recorded scans (no Gazebo, no ROS graph): L1b evaluation and the L4 optimiser ablation.

  run_offline.py [--smoke] [--dry-run] [--out DIR] [--only L1b_eval,L4]
Needs the runs of blocks L1b and L1 (scan.txt in every run directory). Resumable: a finished CSV is kept.
"""
import argparse
import glob
import json
import os
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from lib import configs, geom, runner          # noqa: E402

SEEDS = 5


def bank(root, env):
    """Scans of the L1b bank plus the L1 runs (one per pose: the EMRA_L run)."""
    lines = []
    for pat in (f'L1b/runs/{env}_s*', f'L1/runs/{env}_p*_EMRA_L'):
        for d in sorted(glob.glob(os.path.join(root, pat))):
            f = os.path.join(d, 'scan.txt')
            if os.path.isfile(f) and runner.is_done(d):
                lines.append(open(f).read())
    return lines


def tool():
    p = subprocess.run(['ros2', 'pkg', 'prefix', 'emra_nav_experiments'], capture_output=True, text=True)
    if p.returncode:
        sys.exit('emra_nav_experiments is not built / sourced')
    return os.path.join(p.stdout.strip(), 'lib', 'emra_nav_experiments', 'emra_scan_eval')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', default=runner.DEFAULT_OUT)
    ap.add_argument('--smoke', action='store_true', help='2 scans per env, into <out>_smoke')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--only', default='L1b_eval,L4')
    ap.add_argument('--bank-from', default='', help='results root to read the scans from (default: --out)')
    a = ap.parse_args()
    src = a.bank_from or a.out
    out = a.out.rstrip('/') + ('_smoke' if a.smoke else '')
    jobs = [(blk, env, 'global' if blk == 'L1b_eval' else 'ablation') for blk in a.only.split(',') for env in ('A', 'B')]
    for blk, env, mode in jobs:
        d = os.path.join(out, blk)
        csv = os.path.join(d, f'{env}.csv')
        lines = bank(src, env)
        n = min(len(lines), 2) if a.smoke else len(lines)
        if a.dry_run:
            print(f'{blk:9s} env {env}: {n} scans x {SEEDS} seeds, mode {mode} -> {csv}' + (' (done)' if os.path.isfile(csv) else ''))
            continue
        if os.path.isfile(csv):
            print(f'{blk} {env}: already finished ({csv})')
            continue
        if not lines:
            print(f'{blk} {env}: no scans under {src} (run blocks L1b and L1 first)')
            continue
        os.makedirs(d, exist_ok=True)
        bf = os.path.join(d, f'bank_{env}.txt')
        open(bf, 'w').write(''.join(lines[:n]))
        params = configs.write_loc_params(os.path.join(d, 'loc_params.txt'))
        m = geom.Map(geom.map_yaml_of(env))
        t0 = time.time()
        cmd = [tool(), '--map', m.pgm, str(m.res), str(m.ox), str(m.oy), '--bank', bf, '--params', params, '--mode', mode,
               '--seeds', str(SEEDS), '--out', csv + '.partial']
        print(' '.join(cmd), flush=True)
        subprocess.run(cmd, check=True)
        os.replace(csv + '.partial', csv)
        json.dump({'scans': n, 'seeds': SEEDS, 'wall_s': round(time.time() - t0, 1)}, open(csv + '.meta.json', 'w'))


if __name__ == '__main__':
    main()
