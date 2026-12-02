#!/usr/bin/env python3
"""S1: planners x smoothers on the static costmap of each map. Real planner_server + smoother_server, NO Gazebo.

  bench_s1.py [--smoke N] [--dry-run] [--out DIR]                      full S1 (50 random pairs + q1..q3 per env)
  bench_s1.py --timing 200 [--smoothers CONSTR,EMRA_S]                 T1 on the Pi: N timed calls per smoother
One "trial" = (env, query, planner): every smoother smooths that same path (EMRA_S with 5 seeds, the deterministic
ones timed 5 times).
"""
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from lib import configs, geom, metrics, rosio, runner          # noqa: E402

N_RANDOM, MIN_SEP, SEEDS, REPEATS = 50, 2.0, 5, 5
ENVS = ('A', 'B')


def queries(env):
    out = [(f'q{k}', list(map(float, q['start'])), list(map(float, q['goal']))) for k, q in
           ((k, geom.queries(env)[f'q{k}']) for k in (1, 2, 3))]
    pool = geom.sample_poses(env, 400, 7000 + ord(env), clearance=0.30)
    k = 0
    for i in range(0, len(pool) - 1, 2):
        s, g = pool[i], pool[i + 1]
        if math.hypot(s[0] - g[0], s[1] - g[1]) >= MIN_SEP:
            out.append((f'r{k:02d}', s, g))
            k += 1
        if k == N_RANDOM:
            break
    assert k == N_RANDOM
    return out


def trials():
    return [dict(id=f'{env}_{name}_{pl}', world=env, env=env, condition=pl, query=name, start=s, goal=g, cap_s=30.0, expected_s=3.0)
            for env in ENVS for name, s, g in queries(env) for pl in configs.PLANNERS]


class S1Executor:
    def __init__(self, logdir, smoothers):
        rosio.ros_env()
        import rclpy
        self.rclpy = rclpy
        rosio.init_rclpy()
        from rclpy.parameter import Parameter
        self.probe = rosio.make_probe()
        self.probe.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, False)])
        self.logdir, self.stack, self.smoothers = logdir, None, smoothers

    def open_world(self, env, first):
        from nav2_msgs.action import ComputePathToPose, SmoothPath
        d = os.path.join(self.logdir, f'stack_{env}')
        os.makedirs(d, exist_ok=True)
        rosio.kill_leftovers(rosio.NAV_PROCS)
        cfg = configs.write(configs.build_s1(SEEDS), os.path.join(d, 'nav2_s1.yaml'))
        s = geom.queries(env)['q1']['start']
        self.stack = rosio.Stack(self.probe, d, cfg, geom.map_yaml_of(env), loc='none', static_pose=f'{s[0]},{s[1]},0.0')
        # static_pose mode needs use_sim_time false: there is no clock source
        self.stack.proc.stop()
        rosio.kill_leftovers(rosio.NAV_PROCS)
        self.stack.proc = rosio.Proc(['ros2', 'launch', rosio.LAUNCH, f'params:={cfg}', f'map:={geom.map_yaml_of(env)}', 'loc:=none',
                                      f'static_pose:={s[0]},{s[1]},0.0', 'use_sim_time:=false'], os.path.join(d, 'nav.log'))
        self.stack.wait_active(['map_server', 'planner_server', 'smoother_server'], 90.0)
        self.probe.spin(3.0)                                              # global costmap published
        self.plan_ac = self.probe.ActionClient(self.probe, ComputePathToPose, 'compute_path_to_pose')
        self.smooth_ac = self.probe.ActionClient(self.probe, SmoothPath, 'smooth_path')
        for a in (self.plan_ac, self.smooth_ac):
            if not a.wait_for_server(timeout_sec=20):
                raise TimeoutError('planner / smoother action server missing')

    def action(self, client, goal, timeout=15.0):
        import time
        f = client.send_goal_async(goal)
        t0 = time.time()
        while not f.done():
            self.probe.spin(0.002)
            if time.time() - t0 > timeout:
                raise TimeoutError('goal not accepted')
        h = f.result()
        if not h.accepted:
            return None, 0
        r = h.get_result_async()
        while not r.done():
            self.probe.spin(0.002)
            if time.time() - t0 > timeout:
                raise TimeoutError('no action result')
        return r.result().result, r.result().status

    def pose(self, p):
        from geometry_msgs.msg import PoseStamped
        m = PoseStamped()
        m.header.frame_id = 'map'
        m.pose.position.x, m.pose.position.y = float(p[0]), float(p[1])
        m.pose.orientation.z, m.pose.orientation.w = math.sin(p[2] / 2), math.cos(p[2] / 2)
        return m

    def run(self, t, rundir):
        from builtin_interfaces.msg import Duration
        from nav2_msgs.action import ComputePathToPose, SmoothPath
        g = ComputePathToPose.Goal()
        g.start, g.goal, g.planner_id, g.use_start = self.pose(t['start']), self.pose(t['goal']), t['condition'], True
        res, status = self.action(self.plan_ac, g)
        if res is None or status != 4 or len(res.path.poses) < 3:
            return {'planned': False, 'rows': []}
        path = res.path
        raw = np.array([[p.pose.position.x, p.pose.position.y] for p in path.poses])
        blocks = geom.blocks_of(t['env'])
        plan_ms = res.planning_time.sec * 1e3 + res.planning_time.nanosec * 1e-6
        rows = [dict(smoother='NONE', seed=0, call=0, ok=True, time_ms=0.0, plan_ms=plan_ms, **metrics.path_metrics(raw, raw, blocks))]
        paths = {'NONE': raw.round(4).tolist()}
        for sm in self.smoothers:
            calls = [(f'EMRA_S_{s}', s, 0) for s in range(1, SEEDS + 1)] if sm == 'EMRA_S' else [(sm, 0, k) for k in range(REPEATS)]
            for sid, seed, call in calls:
                sg = SmoothPath.Goal()
                sg.path, sg.smoother_id, sg.max_smoothing_duration, sg.check_for_collisions = path, sid, Duration(sec=2), False
                r, st = self.action(self.smooth_ac, sg)
                ok = r is not None and st == 4 and len(r.path.poses) > 1
                ms = (r.smoothing_duration.sec * 1e3 + r.smoothing_duration.nanosec * 1e-6) if r is not None else None
                xy = np.array([[p.pose.position.x, p.pose.position.y] for p in r.path.poses]) if ok else None
                row = dict(smoother=sm, seed=seed, call=call, ok=ok, time_ms=ms, plan_ms=plan_ms)
                if ok:
                    row.update(metrics.path_metrics(xy, raw, blocks))
                    paths.setdefault(sm, xy.round(4).tolist())
                else:
                    row['valid'] = False
                rows.append(row)
        if t['query'].startswith('q'):
            json.dump(paths, open(os.path.join(rundir, 'paths.json'), 'w'))
        return {'planned': True, 'rows': rows}

    def close_world(self):
        if self.stack:
            self.stack.stop()
            self.stack = None

    def close(self):
        self.close_world()
        self.probe.destroy_node()
        self.rclpy.shutdown()


class Timing(S1Executor):
    """T1: repeat the smoothing call on the q1 paths until N calls per smoother are timed."""

    def __init__(self, logdir, smoothers, n):
        super().__init__(logdir, smoothers)
        self.n = n

    def run(self, t, rundir):
        global REPEATS, SEEDS
        rows = []
        while True:
            r = super().run(t, rundir)['rows'][1:]
            if not r:
                raise RuntimeError('no path to smooth')
            rows += r
            if all(sum(1 for x in rows if x['smoother'] == s) >= self.n for s in self.smoothers):
                return {'planned': True, 'rows': rows}


def main():
    ap = runner.arg_parser(__doc__)
    ap.add_argument('--smoothers', default='SIMPLE,SG,CONSTR,EMRA_S')
    ap.add_argument('--timing', type=int, default=0, help='T1 mode: calls per smoother (NavFn q1 of Env A)')
    a = ap.parse_args()
    sm = a.smoothers.split(',')
    if a.smoke > 2:
        ap.error('this is a Gazebo-free test mode: at most --smoke 2')
    if a.timing:
        tr = [t for t in trials() if t['id'] == 'A_q1_NAVFN']
        tr[0].update(id=f'timing_{a.timing}', cap_s=600.0)
        r = runner.Runner('T1_smoother', tr, a, make_executor=lambda d: Timing(d, sm, a.timing))
    else:
        r = runner.Runner('S1', trials(), a, overhead_s=1.0, make_executor=lambda d: S1Executor(d, sm),
                          describe=lambda todo: [f'planners {", ".join(configs.PLANNERS)}; smoothers NONE, {", ".join(sm)}',
                                                 f'EMRA_S seeds 1..{SEEDS}, deterministic smoothers timed {REPEATS}x',
                                                 f'inflation {configs.INFLATION} m, static layer only'])
    runner.main(r)


if __name__ == '__main__':
    main()
