#!/usr/bin/env python3
"""Run one Gazebo block (resumable; finished runs are never repeated or overwritten).

  run_block.py L1|L1b|F1|C1|C2|L2|L3 [--dry-run] [--smoke N] [--only COND,..] [--world A,B] [--out DIR]
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from lib import blocks, configs, geom, runner           # noqa: E402


def describe(todo):
    seen = set()
    for t in todo:
        key = t.get('stack') or t.get('controller') or t['condition']
        if key in seen or t['condition'] == 'SCAN':
            continue
        seen.add(key)
        if t.get('stack'):
            loc, pl, sm, ct = configs.STACKS[t['stack']]
        elif t.get('controller'):
            loc, pl, sm, ct = 'AMCL', 'NAVFN', 'NONE', t['controller']
        else:
            loc, pl, sm, ct = t['condition'], '-', '-', '-'
        yield f'{t["condition"]:12s} localizer={loc:7s} planner={pl:7s} smoother={sm:7s} controller={ct}'
    yield f'base file: {os.path.join(configs.NAV_CFG, "nav2_params.yaml")} + EMRA sections of nav2_params_emra.yaml'
    yield f'shared: inflation {configs.INFLATION} m / scaling {configs.COST_SCALING}, v {configs.V_MAX} m/s, w {configs.W_MAX} rad/s'
    for w in sorted({t['world'] for t in todo}):
        yield f'world {w}: {geom.VARIANTS[w][1]}; map {geom.map_yaml_of(w)}'


def main():
    ap = runner.arg_parser(__doc__)
    ap.add_argument('block', choices=list(blocks.BLOCKS))
    a = ap.parse_args()

    def make(logdir):
        from lib import executors
        cls = {'L1': executors.GlobalLoc, 'L2': executors.GlobalLoc, 'L1b': executors.ScanBank}.get(a.block, executors.Navigate)
        return cls(logdir, a.backend)

    r = runner.Runner(a.block, blocks.BLOCKS[a.block](), a, overhead_s=3.0 if a.block == 'L1b' else 12.0, describe=describe,
                      make_executor=make)
    runner.main(r)


if __name__ == '__main__':
    main()
