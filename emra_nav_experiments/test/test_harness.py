"""Schedules, configs, runner (dry run, resume, crash), Gazebo command lines and the analysis on generated results."""
import csv
import json
import math
import os
import subprocess
import time
import zipfile

import numpy as np
import pytest
import yaml

import analyze
import bench_s1
from lib import blocks, configs, crossing, executors, geom, runner, worlds
from lib import blocks as blocks_mod


def test_trial_counts_match_the_budget():
    n = {k: len(f()) for k, f in blocks.BLOCKS.items()}
    assert n == {'L1': 100, 'L1b': 200, 'F1': 40, 'C1': 40, 'C2': 40, 'L2': 80, 'L3': 20}
    for f in blocks.BLOCKS.values():
        t = f()
        assert len({x['id'] for x in t}) == len(t)
        assert t == f()                                                  # deterministic
    c1, c2 = ({t['id']: t for t in blocks.BLOCKS[b]()} for b in ('C1', 'C2'))
    assert set(c1) == set(c2) and {t['world'] for t in c1.values()} == {'A2', 'B2'}
    for k in c1:                                                         # C1 and C2 differ only in the cylinder
        assert {n for n in c1[k] if c1[k][n] != c2[k][n]} == {'obstacle'}
    first = [t['condition'] for t in blocks.BLOCKS['C1']()[:4]]
    assert sorted(first) == sorted(configs.CONTROLLERS)                  # round robin
    assert len(bench_s1.trials()) == 2 * 53 * 3
    l1 = blocks.BLOCKS['L1']()
    assert {tuple(t['pose']) for t in l1 if t['condition'] == 'AMCL'} == {tuple(t['pose']) for t in l1 if t['condition'] == 'EMRA_L'}


def test_configs_differ_only_in_the_component_under_test():
    base, _ = configs.build(controller='DWB')
    for c in configs.CONTROLLERS:
        p, _ = configs.build(controller=c)
        diff = [k for k in set(configs.flat(p)) | set(configs.flat(base)) if configs.flat(p).get(k) != configs.flat(base).get(k)]
        assert all(k.startswith('controller_server.ros__parameters.FollowPath.') for k in diff), diff
        fp = p['controller_server']['ros__parameters']['FollowPath']
        assert fp['plugin'] == 'emra_nav_experiments::TimedController' and fp['inner_plugin']
        assert fp.get('max_vel_x', fp.get('vx_max', fp.get('desired_linear_vel'))) == 0.26
    for name in configs.STACKS:
        p, bt = configs.build_stack(name)
        for cm in ('local_costmap', 'global_costmap'):
            assert p[cm][cm]['ros__parameters']['inflation_layer']['inflation_radius'] == 0.45
        text = open(bt).read()                                            # same goal-approach rule for every stack
        assert ('SmoothPath' in text) == (configs.STACKS[name][2] != 'NONE')
        assert text.index('NoReplanNearGoal') < text.index('GoalReached') < text.index('ComputePathToPose goal')
        assert p['bt_navigator']['ros__parameters']['goal_reached_tol'] == configs.REPLAN_STOP_M
        assert ('emra_localizer' in p) == (configs.STACKS[name][0] == 'EMRA_L')
        yaml.safe_load(yaml.safe_dump(p))
    p, _ = configs.build(localizer='EMRA_L')
    loc = p['emra_localizer']['ros__parameters']
    assert loc['set_initial_pose'] is False
    assert loc['track']['loss']['adaptive'] is True and loc['clear_costmaps_on_relocalize'] is True       # the v2 kidnap rule
    s1 = configs.build_s1()
    assert len(s1['smoother_server']['ros__parameters']['smoother_plugins']) == 8
    assert {s1['smoother_server']['ros__parameters'][f'EMRA_S_{k}']['random_seed'] for k in range(1, 6)} == {1, 2, 3, 4, 5}


class FakeExec:
    def __init__(self, log, fail=()):
        self.log, self.fail = log, set(fail)

    def open_world(self, w, t):
        self.log.append(('open', w))

    def run(self, t, d):
        if t['id'] in self.fail:
            raise RuntimeError('boom')
        if t['id'] == 'ctrl-c':
            raise KeyboardInterrupt
        self.log.append(('run', t['id']))
        return {'success': True}

    def close_world(self):
        self.log.append(('close',))

    def close(self):
        pass


def make(tmp_path, trials, log, fail=(), extra=()):
    a = runner.arg_parser('x').parse_args(['--out', str(tmp_path), *extra])
    return runner.Runner('T', trials, a, make_executor=lambda d: FakeExec(log, fail))


def T(*ids, world='A'):
    return [dict(id=i, world=world, condition='c', cap_s=1) for i in ids]


def test_runner_resume_crash_and_never_overwrite(tmp_path):
    log = []
    assert make(tmp_path, T('a', 'b', 'c'), log, fail={'b'}).run() == 1
    assert os.path.isfile(tmp_path / 'T/runs/a/result.json') and not os.path.isdir(tmp_path / 'T/runs/b')
    assert os.path.isfile(tmp_path / 'T/runs/b.partial/harness_error.txt')
    stamp = os.path.getmtime(tmp_path / 'T/runs/a/result.json')
    log.clear()
    assert make(tmp_path, T('a', 'b', 'c'), log).run() == 0
    assert [e[1] for e in log if e[0] == 'run'] == ['b'] and os.path.getmtime(tmp_path / 'T/runs/a/result.json') == stamp
    assert json.load(open(tmp_path / 'T/progress.json'))['done'] == 3
    log.clear()
    assert make(tmp_path, T('a', 'b', 'c', 'ctrl-c', 'd'), log).run() == 130
    assert make(tmp_path, T('a', 'd'), log).run() == 0


def test_runner_stops_after_three_errors_and_dry_run(tmp_path, capsys):
    log = []
    make(tmp_path, T(*'abcdef'), log, fail=set('abcdef')).run()
    assert sum(1 for e in log if e[0] == 'open') == 3
    assert make(tmp_path / 'x', T('a', 'b'), log, extra=['--dry-run']).run() == 0
    out = capsys.readouterr().out
    assert '2 to run' in out and not (tmp_path / 'x').exists()
    r = make(tmp_path / 'y', T('a', 'b'), log, extra=['--smoke', '1'])
    r.run()
    assert (tmp_path / 'y_smoke/T/runs/a').is_dir() and not (tmp_path / 'y').exists()
    make(tmp_path / 'z', T('a'), log, extra=['--smoke', '1', '--backend', 'fake']).run()
    assert (tmp_path / 'z_fake/T/runs/a').is_dir() and not (tmp_path / 'z_smoke').exists()


@pytest.mark.parametrize('block', ['L1', 'L1b', 'F1', 'C1', 'C2', 'L2', 'L3', 'S1'])
def test_dry_run_of_every_block(block):
    r = subprocess.run([os.path.join(geom.PKG, 'run.sh'), block, '--dry-run', '--out', '/nonexistent_dry'], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    assert 'to run' in r.stdout and not os.path.exists('/nonexistent_dry')


def test_gazebo_interface_without_gazebo():
    """World files and the pose callback of the Gazebo backend, with stand-in messages."""
    from lib import rosio, worlds
    pytest.importorskip('gz.transport13')
    from gz.msgs10.pose_v_pb2 import Pose_V

    class P:
        gt = None

        def on_gt(self, g):
            self.gt = g
    b = rosio.GzBackend(P(), '/tmp')
    b.world = 'emra_A'
    m = Pose_V()
    for name, x in (('obstacle', 3.0), ('agrobot', 1.5), ('chassis', 0.0)):
        p = m.pose.add()
        p.name, p.position.x = name, x
        p.orientation.w = 1.0
    b.on_poses(m)
    assert b.probe.gt == (1.5, 0.0, 0.0) and b.obstacle_xy() == (3.0, 0.0)
    text, name = worlds.sdf_text('A')
    assert name == 'emra_A' and 'model name="obstacle"' in text and text.count('<collision name="c') == len(geom.blocks_of('A')) + 1


def test_only_one_harness_and_only_own_processes_are_killed(tmp_path, monkeypatch):
    from lib import rosio
    lock = str(tmp_path / 'lock')
    holder = subprocess.Popen(['python3', '-c', f'import sys,time; sys.path.insert(0, {os.path.join(geom.PKG, "scripts")!r}); '
                               f'from lib import rosio; rosio.acquire_lock({lock!r}); print("held", flush=True); time.sleep(30)'],
                              stdout=subprocess.PIPE, text=True)
    try:
        assert holder.stdout.readline().strip() == 'held'
        monkeypatch.setattr(rosio, '_lock', None)
        with pytest.raises(SystemExit, match='another experiment harness is running'):
            rosio.acquire_lock(lock)
    finally:
        holder.kill()
        holder.wait()
    monkeypatch.setattr(rosio, '_lock', None)
    rosio.acquire_lock(lock).close()
    # kill_leftovers leaves processes of other ROS domains alone
    marker = 'emra_nav_test_marker'
    other = subprocess.Popen(['python3', '-c', f'import time  # {marker}\ntime.sleep(30)'], env={**os.environ, 'ROS_DOMAIN_ID': '5'})
    mine = subprocess.Popen(['python3', '-c', f'import time  # {marker}\ntime.sleep(30)'], env={**os.environ, 'ROS_DOMAIN_ID': '81'})
    try:
        monkeypatch.setenv('ROS_DOMAIN_ID', '81')
        time.sleep(0.3)
        rosio.kill_leftovers([marker])
        assert mine.wait(timeout=5) != 0 and other.poll() is None
    finally:
        other.kill()
        mine.kill()


def test_set_pose_is_retried_and_a_dead_helper_replaced(tmp_path):
    from lib import rosio
    pytest.importorskip('gz.transport13')

    class P:
        def spin(self, s):
            pass
    b = rosio.GzBackend(P(), '/tmp')
    b.world = 'emra_A'
    log = tmp_path / 'requests'
    # stand-in helper: answers by the entity name, and counts the requests across its restarts
    code = ('import sys, json\n'
            f'for line in sys.stdin:\n    d = json.loads(line); f = open({str(log)!r}, "a"); f.write(line); f.close()\n'
            f'    n = len(open({str(log)!r}).readlines())\n'
            '    if d["name"] == "dies" and n == 1: sys.exit(0)\n'
            '    print("fail" if d["name"] == "never" or (d["name"] == "twice" and n < 3) else "ok", flush=True)\n')
    b.helper_cmd = lambda: ['python3', '-u', '-c', code]
    for name, requests in (('fine', 1), ('twice', 3), ('dies', 2)):
        b.set_pose(name, 1.0, -2.0, 0.05, 0.5)
        sent = [json.loads(x) for x in log.read_text().splitlines()]
        assert len(sent) == requests and sent[-1] == {'world': 'emra_A', 'name': name, 'x': 1.0, 'y': -2.0, 'z': 0.05, 'yaw': 0.5}
        log.write_text('')
    with pytest.raises(RuntimeError, match='failed 4 times'):
        b.set_pose('never', 0, 0, 0, 0)
    assert len(log.read_text().splitlines()) == rosio.SET_POSE_TRIES
    b.stop_helper()
    assert b.helper is None


def test_a_new_simulator_may_start_its_clock_again(monkeypatch):
    """After a restart the clock is back at zero; the probe must accept those transforms (else: TF_OLD_DATA flood)."""
    from lib import rosio
    rclpy = pytest.importorskip('rclpy')
    from geometry_msgs.msg import TransformStamped
    monkeypatch.setenv('ROS_DOMAIN_ID', rosio.FAKE_DOMAIN)
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    rclpy.init()
    try:
        probe = rosio.make_probe()

        def put_tf(sec, x):
            t = TransformStamped()
            t.header.frame_id, t.child_frame_id = 'odom', 'base_footprint'
            t.header.stamp.sec = sec
            t.transform.translation.x = x
            probe.tfb.set_transform(t, 'test')

        def x_now():
            return probe.tfb.lookup_transform('odom', 'base_footprint', rclpy.time.Time()).transform.translation.x
        put_tf(600, 1.0)
        put_tf(2, 2.0)
        assert x_now() == 1.0                                            # the problem: the new sim is ignored
        probe.gt = probe.scan = 'old'
        probe.new_world()
        put_tf(2, 2.0)
        assert x_now() == 2.0 and probe.gt is None and probe.scan is None
        probe.destroy_node()
    finally:
        rclpy.shutdown()


def test_a_failed_nav2_start_is_noticed_and_repeated(tmp_path, monkeypatch):
    from lib import rosio

    class P:
        def __getattr__(self, name):
            return lambda *a, **k: False
    starts = []

    class FakeProc:
        def __init__(self, cmd, log):
            starts.append(log)
            open(log, 'ab').write(rosio.BRINGUP_FAILED + b'\n' if len(starts) < 3 else b'all fine\n')

        def alive(self):
            return True

        def stop(self, *a):
            pass
    monkeypatch.setattr(rosio, 'Proc', FakeProc)
    monkeypatch.setattr(rosio, 'kill_leftovers', lambda p: None)
    ex = executors.Executor.__new__(executors.Executor)
    ex.probe, ex.stack = P(), None
    ex.launch(lambda: ex.stack.check(), str(tmp_path), 'cfg.yaml')      # the log of the earlier attempts does not count
    assert len(starts) == 3 and ex.stack is not None
    starts.clear()
    os.remove(tmp_path / 'nav.log')

    def never():
        raise TimeoutError('not active')
    with pytest.raises(TimeoutError):
        ex.launch(never, str(tmp_path), 'cfg.yaml')
    assert len(starts) == rosio.STACK_TRIES and ex.stack is None


def test_kill_and_ctrl_c_interrupt_a_block_cleanly(tmp_path):
    """SIGTERM / SIGINT must arrive as KeyboardInterrupt with rclpy still alive, so that the runner stops tidily."""
    from lib import rosio
    code = (f'import sys, os, signal, time; sys.path.insert(0, {os.path.join(geom.PKG, "scripts")!r})\n'
            'from lib import rosio\nimport rclpy\nrosio.init_rclpy()\n'
            'for s in (signal.SIGINT, signal.SIGTERM):\n'
            '    try:\n        os.kill(os.getpid(), s); time.sleep(2)\n'
            '    except KeyboardInterrupt:\n        print("interrupted", rclpy.ok())\n')
    r = subprocess.run(['python3', '-c', code], capture_output=True, text=True, timeout=60,
                       env={**os.environ, 'ROS_DOMAIN_ID': rosio.FAKE_DOMAIN})
    assert r.stdout.split('\n')[:2] == ['interrupted True'] * 2, r.stdout + r.stderr


@pytest.mark.parametrize('env', ['A2', 'B2'])
def test_dynamic_arenas_and_their_crossing(env):
    base = geom.blocks_of(env[0])
    assert np.allclose(geom.blocks_of(env), 2 * base, atol=1e-3)                  # the same shapes, twice the size
    m = geom.Map(geom.map_yaml_of(env))
    assert m.w * m.res > 9 and m.occupied.any() and m.free.any()
    q = geom.queries(env)
    d, blocks = q['dynamic'], geom.blocks_of(env)
    c = d['crossing']
    assert c == crossing.choose(d['ref_path'], blocks)                            # the stored crossing follows the rule
    path, s = crossing.arc(d['ref_path'])
    assert np.allclose(path[0], q['q1']['start'][:2], atol=0.1) and np.allclose(path[-1], q['q1']['goal'][:2], atol=0.1)
    start, end, cross = (np.array(c[k]) for k in ('start', 'end', 'cross'))
    run = start + np.linspace(0, 1, 300)[:, None] * (end - start)
    assert geom.dist_to_boxes(run, blocks).min() >= worlds.OBSTACLE_RADIUS       # never inside a wall
    warn = np.linalg.norm(start - cross) / worlds.OBSTACLE_SPEED
    assert warn == pytest.approx(crossing.WARN_S, abs=0.01)
    assert (c['s_cross'] - c['s_trigger']) / configs.V_MAX == pytest.approx(warn, abs=0.01)   # both arrive together
    u = (cross - start) / np.linalg.norm(cross - start)
    for tb in np.arange(0, warn, 0.1):                                            # seen for the whole approach
        robot = path[np.searchsorted(s, c['s_cross'] - configs.V_MAX * tb)]
        assert crossing.in_sight(robot, cross - u * worlds.OBSTACLE_SPEED * tb, blocks)
    assert np.linalg.norm(end - cross) >= crossing.EXIT_MIN
    c2 = [t for t in blocks_mod.BLOCKS['C2']() if t['world'] == env]
    assert len(c2) == 20 and c2[0]['env'] == env[0] and c2[0]['start'] == q['q1']['start']


def test_obstacle_is_started_by_progress_and_removed():
    calls = []

    class B:
        def place_obstacle(self, xy):
            calls.append(('place', tuple(xy)))

        def move_obstacle(self, v):
            calls.append(('move', tuple(np.round(v, 3))))

    class P:
        gt = None
    ex = executors.Navigate.__new__(executors.Navigate)
    ex.backend, ex.probe = B(), P()
    d = geom.queries('A2')['dynamic']
    path, s = crossing.arc(d['ref_path'])
    c, ob = d['crossing'], {'state': 'wait', 'plan': None}
    ex.probe.gt = (*path[np.searchsorted(s, c['s_trigger'] - 0.2)], 0.0)
    ex.obstacle_logic({}, ob, 'A2', 10.0, True)
    assert ob['state'] == 'wait' and not calls
    ex.probe.gt = (*path[np.searchsorted(s, c['s_trigger'] + 0.01)], 0.0)
    ex.obstacle_logic({}, ob, 'A2', 20.0, True)
    assert ob['state'] == 'moving' and calls[0] == ('place', tuple(c['start']))
    assert np.hypot(*calls[1][1]) == pytest.approx(worlds.OBSTACLE_SPEED, abs=0.001)
    ex.obstacle_logic({}, ob, 'A2', ob['until'], True)
    assert ob['state'] == 'done' and calls[-1] == ('place', (20.0, 20.0))


# ---------------------------------------------------------------- analysis on generated results
def put(root, block, ident, d, files=()):
    p = os.path.join(root, block, 'runs', ident)
    os.makedirs(p, exist_ok=True)
    json.dump({**d, 'id': ident, 'status': 'done', 'wall_s': 10, 'backend': 'gz'}, open(os.path.join(p, 'result.json'), 'w'))
    for name, header, rows in files:
        with open(os.path.join(p, name), 'w') as f:
            w = csv.writer(f)
            w.writerow(header)
            w.writerows(rows)
    return p


def fake_results(root):
    rng = np.random.default_rng(0)
    track = [[t, 0.26 * t, 0.5, 0, 0.26 * t + 0.02, 0.5, 0, 0.26, 0.1] for t in np.arange(0, 30, 0.5)]
    head = ['t', 'gt_x', 'gt_y', 'gt_th', 'est_x', 'est_y', 'est_th', 'cmd_v', 'cmd_w']
    cyc = ('cycles.csv', ['t', 'wall_ms', 'thread_cpu_ms', 'failed'], [[i * 0.05, 3 + rng.random(), 2, 0] for i in range(100)])

    def loc(ok, t):
        return dict(t_first_correct_s=t if ok else None, t_declared_s=t, err_xy_m=0.03 if ok else 1.0, err_yaw_deg=1.0 if ok else 40.0,
                    success_10_5=ok, success_25_10=ok, false_confident=not ok, travel_m=0.0, travel_rot_deg=0.0, cpu_pct=3.0)
    for t in blocks.BLOCKS['L1']():
        m = {'EMRA_L': loc(t['rep'] % 10 != 0, 0.2 + rng.random())} if t['condition'] == 'EMRA_L' else \
            {'AMCL_G': loc(False, 8.0), 'AMCL_GS': loc(t['rep'] % 2 == 0, 15 + rng.random())}
        put(root, 'L1', t['id'], {**t, 'methods': m})
    for t in blocks.BLOCKS['L2']():
        put(root, 'L2', t['id'], {**t, 'methods': {'EMRA_L': loc(t['rep'] % 3 != 0, 0.3)}})
    for t in blocks.BLOCKS['L3']():
        put(root, 'L3', t['id'], {**t, 'detected': t['condition'] == 'EMRA_L' or None, 't_detect_s': 2.0 if t['condition'] == 'EMRA_L' else None,
                                  't_recover_s': 5.0 if t['condition'] == 'EMRA_L' else None, 'recover_success': t['condition'] == 'EMRA_L'})
    for block in ('C1', 'C2', 'F1'):
        for k, t in enumerate(blocks.BLOCKS[block]()):
            ok = k % 7 != 0
            put(root, block, t['id'], {**t, 'success': ok, 'collision': not ok, 'reason': 'none' if ok else 'collision', 'ttg_s': 25 + rng.random() if ok else None,
                                       'exec_len_m': 5.5, 'clear_min_m': 0.1 + 0.05 * rng.random(), 'mean_abs_w': 0.2, 'jerk_rms': 5 + rng.random(),
                                       'osc_per_m': 0.5, 'cycle_ms_med': 3.0 + rng.random(), 'cycle_ms_p95': 5.0, 'cycle_ms_max': 9.0, 'overrun_pct': 0.0,
                                       'cpu_pct': 8.0, 'cpu_total_pct': 30.0 + rng.random(), 'recoveries': 0, 't_ready_s': 3.0, 'dmin_obstacle_m': 0.2,
                                       'ate_rmse_m': 0.04 + 0.01 * rng.random(), 'yaw_err_deg': 1.0, 'rpe_1m_m': 0.02, 'err_stationary_m': 0.01,
                                       'err_moving_m': 0.05, 'rate_hz': 5.0, 'loc_cpu_pct': 2.0},
                [('track.csv', head, track), cyc])
    line = [[x, 0.3] for x in np.linspace(0, 2, 20)]
    for t in bench_s1.trials()[:60]:
        rows = [dict(smoother=s, seed=0, call=0, ok=True, valid=True, time_ms=float(1 + rng.random()), plan_ms=3.0, length_m=5 + rng.random(),
                     bending=float(rng.random()), kappa_max=1.5, pct_above_kappa=0.0, clear_min_m=0.3, clear_mean_m=0.5, hausdorff_m=0.05)
                for s in ('NONE', 'SIMPLE', 'SG', 'CONSTR', 'EMRA_S')]
        p = put(root, 'S1', t['id'], {**t, 'planned': True, 'rows': rows})
        if t['query'] == 'q1':
            json.dump({r['smoother']: line for r in rows}, open(os.path.join(p, 'paths.json'), 'w'))
    for env in 'AB':
        for blk in ('L1b_eval', 'L4'):
            os.makedirs(os.path.join(root, blk), exist_ok=True)
            with open(os.path.join(root, blk, f'{env}.csv'), 'w') as f:
                f.write('scan,method,variant,seed,accepted,score,ratio,x,y,th,err_xy_m,err_yaw_deg,evals,evals_to_success,time_ms\n')
                for s in range(8):
                    if blk == 'L1b_eval':
                        f.write(f'{env}_s{s:03d},EMRA_L,pipeline,1,1,0.9,1.4,0,0,0,0.02,0.5,20000,-1,9.0\n')
                    else:
                        for me, va in (('EMRA', 'seeded'), ('MRA', 'seeded'), ('PSO', 'seeded'), ('RANDOM', 'seeded'), ('EMRA', 'raw'), ('PSO', 'raw'), ('EXHAUSTIVE', 'grid')):
                            f.write(f'{env}_s{s:03d},{me},{va},1,1,{0.9 - 0.01 * rng.random()},1.4,0,0,0,{0.02 + rng.random() * 0.1},0.5,20000,{500 + s},9.0\n')
    os.makedirs(os.path.join(root, 'T1'), exist_ok=True)
    open(os.path.join(root, 'T1', 'calls.csv'), 'w').write('plugin,mode,call_ms,cpu_pct\nEMRA_L,global,40,\nMPPI,cycle,12,40\n')


def test_analysis_produces_the_package(tmp_path):
    root = str(tmp_path / 'r')
    fake_results(root)
    analyze.Package(root, os.path.join(root, 'package')).build(True)
    pk = os.path.join(root, 'package')
    for t in ('tab_loc_global', 'tab_loc_robust', 'tab_loc_track', 'tab_loc_ablation', 'tab_smooth', 'tab_ctrl', 'tab_ctrl_dyn', 'tab_full', 'tab_onboard'):
        assert os.path.isfile(f'{pk}/tables/{t}.csv'), t
        assert os.path.isfile(f'{pk}/per_run/{t}.csv'), t
    for f in ('loc_conv', 'loc_err_time', 'loc_fail_map', 'smooth_paths', 'ctrl_traj', 'ctrl_timing', 'full_traj'):
        assert os.path.getsize(f'{pk}/figs/{f}.pdf') > 1000 and os.path.isfile(f'{pk}/figs/{f}.csv'), f
    g = list(csv.DictReader(open(f'{pk}/tables/tab_loc_global.csv')))
    emra = next(r for r in g if r['method'] == 'EMRA_L' and r['env'] == 'all')
    assert int(emra['n']) == 50 and float(emra['success_rate']) == pytest.approx(0.88) and any(r['method'] == 'EMRA_L_bank' for r in g)
    assert float(emra['success_ci_lo']) < 0.88 < float(emra['success_ci_hi'])
    c = list(csv.DictReader(open(f'{pk}/tables/tab_ctrl.csv')))
    assert {r['env'] for r in c} == {'A', 'B', 'all'} and {r['controller'] for r in c} == set(configs.CONTROLLERS)
    for col in ('ttg_s_mean', 'ttg_s_iqr', 'jerk_rms_median', 'cycle_ms_p95_mean', 'success_ci_hi'):
        assert col in c[0]
    tests = list(csv.DictReader(open(f'{pk}/stats/tab_ctrl_tests.csv')))
    assert {'friedman', 'wilcoxon', 'fisher', 'mcnemar'} & {t['test'] for t in tests}
    assert any(t['p_holm'] for t in tests)
    z = [f for f in os.listdir(root) if f.endswith('.zip')][0]
    names = zipfile.ZipFile(os.path.join(root, z)).namelist()
    assert 'SUMMARY.md' in names and 'tables/tab_full.csv' in names
