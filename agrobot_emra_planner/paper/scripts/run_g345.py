#!/usr/bin/env python3
"""G3 (time-budget sweep), G4 (ablation) and G5 (sensitivity) with ASEMRA through bench_plan.py. One planner server per env.
   run_g345.py [G3|G4|G5 ...]"""
import itertools, os, subprocess, sys
ROOT = os.path.expanduser('~/emra_results')
G = lambda *a: subprocess.run([f'{ROOT}/scripts/sim/g1_ctl.sh', *a], check=True)
def bench(env, out, variant, q, runs, params, planner='ASEMRA'):
    cmd = ['python3', f'{ROOT}/scripts/bench_plan.py', '--env', env, '--planners', planner, '--queries', q, '--runs', str(runs), '--out', out, '--variant', variant]
    for p in params: cmd += ['--param', p]
    r = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=os.environ)
    if r.returncode: print('FAILED', env, out, variant, r.stderr[-300:], flush=True)
    return r.returncode

want = set(sys.argv[1:]) or {'G3', 'G4', 'G5'}
G4 = {'full': [], 'no_seed': ['use_astar_seed=false'], 'no_fallback': ['use_fallback=false'], 'mra_K': ['k_schedule=mra'], 'no_noise': ['phase1_noise=0.0'],
      'inflation_cost': ['clearance_cost=inflation'], 'plain_astar_seed': ['astar_use_voronoi=false'], 'no_bend': ['w_bend=0.0'], 'no_curv': ['w_curv=0.0'],
      'no_voronoi': ['w_voronoi=0.0'], 'no_voronoi_all': ['w_voronoi=0.0', 'astar_use_voronoi=false']}
for env in 'AB':
    G('start', env)
    try:
        if 'G3' in want:
            for b in (10, 25, 50, 100, 200, 500, 1000): bench(env, 'raw/G3', f'b{b}', 'q1', 30, [f'time_budget_ms={b}'])
            print(env, 'G3 done', flush=True)
        if env == 'B' and 'G4' in want:
            for v, p in G4.items(): bench('B', 'raw/G4', v, 'q1,q2,q3', 30, p)
            print('B G4 done', flush=True)
        if 'G5' in want:
            if env == 'B':
                for n, m in itertools.product((10, 20, 30, 50), (5, 10, 15, 20)):
                    bench('B', 'raw/G5', f'n{n}_m{m}', 'q1', 20, [f'population_size={n}', 'control_spacing=0.05', f'max_control_points={m}'])
                for name, key, vals in (('dmax', 'voronoi_dmax', (0.25, 0.5, 1.0, 1.5, 2.0)), ('alpha', 'voronoi_alpha', (0.1, 0.3, 0.6, 1.0)),
                                        ('wvor', 'w_voronoi', (0.0, 0.5, 1.0, 2.0, 4.0)), ('wbend', 'w_bend', (0.0, 0.1, 0.5, 1.0, 2.0)),
                                        ('rmin', 'min_turn_radius', (0.3, 0.5, 0.8))):
                    for v in vals: bench('B', 'raw/G5', f'{name}_{v}', 'q1', 20, [f'{key}={v}'])
            if env == 'A':
                for v in (0.25, 0.5, 1.0, 1.5, 2.0): bench('A', 'raw/G5', f'dmax_{v}', 'q2', 20, [f'voronoi_dmax={v}'])
            print(env, 'G5 done', flush=True)
    finally:
        G('stop')
print('G345_DONE')
