"""The trial schedule of every Gazebo block (Section 4). Pure functions of fixed seeds: the same on every machine."""
import math
import os

import yaml

from lib import configs, geom, runner

SEED_POSES = {'L1_A': 101, 'L1_B': 102, 'L1b_A': 201, 'L1b_B': 202, 'L2_A_noise3': 301, 'L2_A_moved': 302, 'L2_A_unmapped': 303,
              'L2_Sym': 304}
N_L1, N_L1B, N_L2, N_NAV, N_KIDNAP = 25, 100, 20, 5, 5
ENVS = ('A', 'B')


def poses(block, variant, n):
    """Poses are stored in envs/poses/ so that they can be inspected; regenerated only if missing."""
    key = f'{block}_{variant}'
    path = os.path.join(geom.PKG, 'envs', 'poses', f'poses_{key}.yaml')
    if os.path.isfile(path):
        d = yaml.safe_load(open(path))
        assert len(d['poses']) == n, f'{path}: expected {n} poses'
        return d['poses']
    p = geom.sample_poses(variant, n, SEED_POSES[key])
    os.makedirs(os.path.dirname(path), exist_ok=True)
    yaml.safe_dump({'variant': variant, 'seed': SEED_POSES[key], 'clearance_m': 0.30, 'poses': p}, open(path, 'w'), default_flow_style=None)
    return p


def l1():
    out = []
    for env in ENVS:
        ps = poses('L1', env, N_L1)
        for r, cond in runner.interleave(range(N_L1), ('EMRA_L', 'AMCL'), 1000 + ord(env)):
            cap = 10.0 if cond == 'EMRA_L' else 35.0
            out.append(dict(id=f'{env}_p{r:02d}_{cond}', world=env, env=env, condition=cond, pose=ps[r], rep=r, seed=1,
                            cap_s=cap, expected_s=cap))
    return out


def l1b():
    return [dict(id=f'{env}_s{k:03d}', world=env, env=env, condition='SCAN', pose=ps, rep=k, cap_s=15.0, expected_s=2.0)
            for env in ENVS for k, ps in enumerate(poses('L1b', env, N_L1B))]


def l2():
    return [dict(id=f'{v}_p{k:02d}_EMRA_L', world=v, env=geom.VARIANTS[v][0] if v != 'Sym' else 'Sym', condition='EMRA_L', variant=v,
                 pose=ps, rep=k, seed=1, cap_s=10.0) for v in ('A_noise3', 'A_moved', 'A_unmapped', 'Sym')
            for k, ps in enumerate(poses('L2', v, N_L2))]


def _nav(ident, env, cond, rep, cap, world=None, **kw):
    q = geom.queries(world or env)['q1']
    return dict(id=ident, world=world or env, env=env, condition=cond, rep=rep, seed=rep + 1, start=list(map(float, q['start'])),
                goal=list(map(float, q['goal'])), cap_s=float(cap), **kw)


def l3():
    out = []
    for env in ENVS:
        q = geom.queries(env)['q1']
        straight = math.hypot(q['goal'][0] - q['start'][0], q['goal'][1] - q['start'][1])
        for r, cond in runner.interleave(range(N_KIDNAP), ('EMRA_L', 'AMCL_K'), 3000 + ord(env)):
            out.append(_nav(f'{env}_k{r}_{cond}', env, cond, r, 90, stack='ONLY_L' if cond == 'EMRA_L' else 'DEFAULT', kidnap=True,
                            kidnap_after_m=round(0.35 * straight, 2), kidnap_seed=4000 + 10 * ord(env) + r, expected_s=45.0))
    return out


def c1(dynamic=False):
    """C1 runs in the real arenas. C2 (dynamic) runs in the same shapes scaled x2 (world A2 / B2), which leave room for a
    moving obstacle; `env` stays A / B for the tables."""
    out = []
    for env in ENVS:
        for r, cond in runner.interleave(range(N_NAV), configs.CONTROLLERS, (5200 if dynamic else 5100) + ord(env)):
            if dynamic:
                out.append(_nav(f'{env}2_r{r}_{cond}', env, cond, r, 150, world=env + '2', controller=cond, obstacle=True,
                                expected_s=60.0))
            else:
                out.append(_nav(f'{env}_r{r}_{cond}', env, cond, r, 90, controller=cond, obstacle=False, expected_s=30.0))
    return out


def f1():
    out = []
    for env in ENVS:
        for r, cond in runner.interleave(range(N_NAV), tuple(configs.STACKS), 6000 + ord(env)):
            out.append(_nav(f'{env}_r{r}_{cond}', env, cond, r, 90, stack=cond, still_s=20.0, expected_s=50.0,
                            bag=bool(r == 0 and cond == 'DEFAULT')))
    return out


BLOCKS = {'L1': l1, 'L1b': l1b, 'F1': f1, 'C1': c1, 'C2': lambda: c1(True), 'L2': l2, 'L3': l3}
ORDER = ['L1', 'L1b', 'F1', 'C1', 'C2', 'L2', 'L3']
