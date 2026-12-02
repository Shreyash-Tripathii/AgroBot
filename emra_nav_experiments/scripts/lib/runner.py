"""Trial scheduling, resume after a crash / Ctrl-C, dry run and progress reporting. No ROS in this file.

A block gives a list of trials (dicts with at least id, world, condition, cap_s). The runner groups them by world (one
simulator launch per world), runs each into <out>/<block>/runs/<id>.partial and renames it to <id> only when
result.json is complete. A finished run is never touched again; a partial one is moved aside and repeated.
"""
import argparse
import json
import os
import random
import shutil
import sys
import time
import traceback

DEFAULT_OUT = os.path.expanduser('~/emra_nav_results')


def interleave(rounds, conditions, seed):
    """[(round, condition)]: round-robin over the rounds, the order of the conditions reshuffled in every round."""
    rng = random.Random(seed)
    out = []
    for r in rounds:
        c = list(conditions)
        rng.shuffle(c)
        out += [(r, x) for x in c]
    return out


def arg_parser(doc):
    ap = argparse.ArgumentParser(description=doc, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', default=DEFAULT_OUT, help='results root (default %(default)s)')
    ap.add_argument('--backend', choices=('gz', 'fake'), default='gz', help='fake = kinematic stand-in (testing only)')
    ap.add_argument('--dry-run', action='store_true', help='print the schedule, configs and output paths; start nothing')
    ap.add_argument('--smoke', type=int, default=0, metavar='N', help='run only the first N unfinished trials')
    ap.add_argument('--only', default='', help='comma separated conditions to run (default all)')
    ap.add_argument('--world', default='', help='comma separated worlds to run (default all)')
    return ap


def is_done(rundir):
    p = os.path.join(rundir, 'result.json')
    if not os.path.isfile(p):
        return False
    try:
        return json.load(open(p)).get('status') == 'done'
    except (ValueError, OSError):
        return False


def select(trials, args):
    if args.only:
        keep = set(args.only.split(','))
        trials = [t for t in trials if t['condition'] in keep]
    if args.world:
        keep = set(args.world.split(','))
        trials = [t for t in trials if t['world'] in keep]
    order = []
    for t in trials:
        if t['world'] not in order:
            order.append(t['world'])
    return [t for w in order for t in trials if t['world'] == w]


def write_json(path, d):
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(d, f, indent=1, default=float)
    os.replace(tmp, path)


def estimate_s(trials, overhead_s):
    return sum(t.get('expected_s', t['cap_s']) + overhead_s for t in trials)


class Runner:
    """executor must provide: open_world(world, first_trial), run(trial, rundir) -> dict, close_world(), close()."""

    def __init__(self, block, trials, args, overhead_s=12.0, describe=None, make_executor=None, smoke_out_suffix='_smoke'):
        self.block, self.args, self.overhead = block, args, overhead_s
        self.trials = select(trials, args)
        self.describe, self.make_executor = describe, make_executor
        root = args.out
        if args.backend == 'fake':
            root = args.out.rstrip('/') + '_fake'                  # stand-in runs never mix with Gazebo runs ...
        elif args.smoke:
            root = args.out.rstrip('/') + smoke_out_suffix         # ... and Gazebo smoke runs never with real ones
        self.dir = os.path.join(root, block)

    def rundir(self, t):
        return os.path.join(self.dir, 'runs', t['id'])

    def todo(self):
        t = [x for x in self.trials if not is_done(self.rundir(x))]
        return t[:self.args.smoke] if self.args.smoke else t

    def dry_run(self):
        todo = self.todo()
        print(f'block {self.block}: {len(self.trials)} trials, {len(self.trials) - len(todo) if not self.args.smoke else 0} already '
              f'finished, {len(todo)} to run  (backend {self.args.backend})')
        print(f'output: {self.dir}')
        print(f'estimated time (cap-based upper bound): {estimate_s(todo, self.overhead) / 60:.0f} min')
        for i, t in enumerate(todo):
            extra = ' '.join(f'{k}={t[k]}' for k in ('pose', 'rep', 'seed') if k in t)
            print(f'{i:4d}  {t["id"]:34s} world={t["world"]:11s} cond={t["condition"]:12s} cap={t["cap_s"]:>4.0f}s {extra}')
        if self.describe:
            print('configs:')
            for line in self.describe(todo):
                print('  ' + line)

    def run(self):
        if self.args.dry_run:
            self.dry_run()
            return 0
        todo = self.todo()
        os.makedirs(os.path.join(self.dir, 'runs'), exist_ok=True)
        if not todo:
            print(f'{self.block}: nothing to do, all runs finished ({self.dir})')
            return 0
        ex = self.make_executor(self.dir)
        durations, errors, world, failed = [], 0, None, 0
        t_block = time.time()
        try:
            for i, t in enumerate(todo):
                if t['world'] != world:
                    if world is not None:
                        ex.close_world()
                    world = t['world']
                    ex.open_world(world, t)
                final, part = self.rundir(t), self.rundir(t) + '.partial'
                for d in (part, final):
                    if os.path.isdir(d):
                        shutil.move(d, f'{d}.aborted_{int(time.time())}')
                os.makedirs(part)
                t0 = time.time()
                try:
                    res = ex.run(t, part)
                    res = {**t, **res, 'status': 'done', 'wall_s': round(time.time() - t0, 1),
                           'finished': time.strftime('%Y-%m-%dT%H:%M:%S'), 'backend': self.args.backend}
                    write_json(os.path.join(part, 'result.json'), res)
                    os.rename(part, final)
                    errors = 0
                    brief = {k: res[k] for k in ('success', 'success_10_5', 't_first_correct_s', 'ttg_s', 'err_xy_m', 'recover_success') if k in res}
                    print(f'[{self.block} {i + 1}/{len(todo)}] {t["id"]}: {brief} ({res["wall_s"]} s)', flush=True)
                except KeyboardInterrupt:
                    raise
                except Exception as e:                       # harness failure: NOT a result of the method, retried on resume
                    errors += 1
                    failed += 1
                    with open(os.path.join(part, 'harness_error.txt'), 'w') as f:
                        f.write(traceback.format_exc())
                    print(f'[{self.block} {i + 1}/{len(todo)}] {t["id"]}: HARNESS ERROR {type(e).__name__}: {e} (see {part})', flush=True)
                    ex.close_world()
                    world = None
                    if errors >= 3:
                        print('three harness errors in a row: stopping. Fix the cause and run the same command again.')
                        break
                durations.append(time.time() - t0)
                mean = sum(durations) / len(durations)
                done = sum(1 for x in self.trials if is_done(self.rundir(x)))
                write_json(os.path.join(self.dir, 'progress.json'), dict(
                    block=self.block, total=len(self.trials), done=done, mean_run_s=round(mean, 1),
                    elapsed_s=round(time.time() - t_block, 1), eta_s=round(mean * (len(todo) - i - 1)),
                    updated=time.strftime('%Y-%m-%dT%H:%M:%S')))
                if (i + 1) % 10 == 0 and i + 1 < len(todo):
                    left = mean * (len(todo) - i - 1)
                    print(f'--- {done}/{len(self.trials)} done; projected finish {time.strftime("%H:%M", time.localtime(time.time() + left))} '
                          f'({left / 60:.0f} min left, {mean:.0f} s per run)', flush=True)
        except KeyboardInterrupt:
            print('\ninterrupted: finished runs are kept; run the same command again to continue.')
            return 130
        finally:
            ex.close()
        done = sum(1 for x in self.trials if is_done(self.rundir(x)))
        print(f'{self.block}: {done}/{len(self.trials)} runs finished in {(time.time() - t_block) / 60:.1f} min -> {self.dir}')
        return 0 if not failed else 1


def main(runner):
    sys.exit(runner.run())
