"""What one trial of each Gazebo block does. All ROS access goes through lib/rosio.py."""
import json
import math
import os
import time

import numpy as np

from lib import configs, geom, metrics, rosio, worlds

KIDNAP_CAP = 60.0
AMCL_STILL_S, AMCL_TOTAL_S, AMCL_SPIN_W, AMCL_TURNS = 10.0, 35.0, 0.5, 2.0
EMRA_CAP_S = 10.0
CPU_LOC = {'EMRA_L': ['lib/agrobot_emra_localization/emra_localizer'], 'AMCL': ['lib/nav2_amcl/amcl']}


def scan_line(ident, scan, lidar, gt):
    r = ' '.join('inf' if not math.isfinite(v) else f'{v:.4f}' for v in scan.ranges)
    return (f'{ident} {scan.angle_min:.8f} {scan.angle_increment:.10f} {scan.range_min:.3f} {scan.range_max:.3f} '
            f'{lidar[0]:.4f} {lidar[1]:.4f} {lidar[2]:.5f} {gt[0]:.4f} {gt[1]:.4f} {gt[2]:.5f} {len(scan.ranges)} {r}\n')


def save_csv(path, header, rows):
    with open(path, 'w') as f:
        f.write(','.join(header) + '\n')
        for r in rows:
            f.write(','.join('' if v is None else (f'{v:.5f}' if isinstance(v, float) else str(v)) for v in r) + '\n')


class Executor:
    def __init__(self, logdir, backend='gz'):
        rosio.ros_env(backend)
        import rclpy
        self.rclpy = rclpy
        rosio.init_rclpy()
        self.probe = rosio.make_probe()
        self.logdir = logdir
        self.backend = (rosio.FakeBackend if backend == 'fake' else rosio.GzBackend)(self.probe, logdir)
        self.stack = None

    def open_world(self, world, first):
        self.world = world
        self.probe.gt = None
        self.probe.noise = 0.0
        self.backend.start(world, first.get('pose') or first.get('start'))

    def close_world(self):
        self.stop_stack()
        self.backend.stop()

    def close(self):
        try:
            self.close_world()
        finally:
            self.probe.destroy_node()
            if self.rclpy.ok():
                self.rclpy.shutdown()

    def stop_stack(self):
        if self.stack:
            self.stack.stop()
            self.stack = None
        try:
            self.probe.drive(0.0, 0.0)
        except Exception:
            pass

    def place(self, pose, settle=2.0):
        self.stop_stack()
        self.backend.place_obstacle((20.0, 20.0))
        self.backend.teleport(pose)
        self.probe.sim_sleep(settle)
        gt = self.probe.gt
        if gt is None or math.hypot(gt[0] - pose[0], gt[1] - pose[1]) > 0.10:
            raise RuntimeError(f'teleport failed: asked {pose[:2]}, ground truth {gt}')

    def launch(self, ready, *args, **kw):
        """Start the Nav2 stack of one run and wait with ready() until it is up. A failed start is repeated: nothing has
        been measured yet."""
        for attempt in range(1, rosio.STACK_TRIES + 1):
            self.probe.reset_records()
            self.probe.clear_tf()
            self.stack = rosio.Stack(self.probe, *args, **kw)
            try:
                return ready()
            except (RuntimeError, TimeoutError) as e:
                self.stop_stack()
                if attempt == rosio.STACK_TRIES:
                    raise
                print(f'  Nav2 start {attempt}/{rosio.STACK_TRIES} failed, starting it again: {e}', flush=True)
                self.probe.spin(2.0)

    def noise_setup(self, world):
        if world == 'A_noise3':
            self.probe.noise = math.sqrt(9.0 - 1.0) * geom.SIM_LIDAR_STDDEV      # total standard deviation x3
            return '/scan_noisy'
        self.probe.noise = 0.0
        return None


class ScanBank(Executor):
    """L1b: teleport, wait, keep one scan + ground truth."""

    def run(self, t, rundir):
        self.place(t['pose'], 1.0)
        s = self.probe.fresh_scan(self.probe.now())
        self.probe.spin(0.05)
        line = scan_line(t['id'], s, self.probe.lidar_in_base(), self.probe.gt)
        open(os.path.join(rundir, 'scan.txt'), 'w').write(line)
        return {'beams': len(s.ranges), 'gt': list(self.probe.gt)}


class GlobalLoc(Executor):
    """L1 / L2: cold-start global localization from standstill (AMCL then spins)."""

    def run(self, t, rundir):
        method = t['condition']                       # EMRA_L or AMCL
        scan_topic = self.noise_setup(self.world)
        self.place(t['pose'])
        p = self.probe
        params, _ = configs.build(localizer=method, seed=t['seed'], scan_topic=scan_topic)
        cfg = configs.write(params, os.path.join(rundir, 'nav2.yaml'))

        def ready():
            if method == 'AMCL':
                return self.stack.wait_active(['map_server', 'amcl'])
            w0 = time.time()
            while not p.states:                       # the first state message is published at activation: t = 0
                self.stack.check()
                if time.time() - w0 > 40:
                    raise TimeoutError('emra_localizer did not start (see nav.log)')
                p.spin(0.02)
        self.launch(ready, rundir, cfg, geom.map_yaml_of(self.world), loc='emra' if method == 'EMRA_L' else 'amcl')
        if method == 'EMRA_L':
            t0, cap = p.states[0][0], EMRA_CAP_S
        else:
            p.sim_sleep(0.5)
            p.reset_records()
            if p.call(p._Empty, '/reinitialize_global_localization', timeout=5.0) is None:
                raise RuntimeError('AMCL global initialisation service not available')
            t0, cap = p.now(), AMCL_TOTAL_S
        scan = p.fresh_scan(t0 - 0.2)
        open(os.path.join(rundir, 'scan.txt'), 'w').write(scan_line(t['id'], scan, p.lidar_in_base(), p.gt))
        cpu0, w0 = rosio.cpu_seconds(CPU_LOC[method]), time.time()
        rows, next_s, next_u, turned, last_yaw, spin_t0 = [], 0.0, 0.0, 0.0, None, None
        while True:
            p.spin(0.005)
            el = p.now() - t0
            if el >= cap or time.time() - w0 > 3 * cap + 20:
                break
            if method == 'AMCL':
                if el < AMCL_STILL_S:
                    if el >= next_u:
                        next_u += 0.2
                        p.call_nowait('/request_nomotion_update')    # lets AMCL keep filtering while standing still
                else:
                    if spin_t0 is None:
                        spin_t0, last_yaw = el, p.gt[2]
                    turned += abs(float(metrics.wrap(p.gt[2] - last_yaw)))
                    last_yaw = p.gt[2]
                    if turned < AMCL_TURNS * 2 * math.pi:
                        p.drive(0.0, AMCL_SPIN_W)
                    else:
                        p.drive(0.0, 0.0)
            if el >= next_s:
                next_s += 0.1
                rows.append((el, *p.gt, *p.estimate()))
        p.drive(0.0, 0.0)
        cpu = 100.0 * (rosio.cpu_seconds(CPU_LOC[method]) - cpu0) / max(time.time() - w0, 1e-3)
        save_csv(os.path.join(rundir, 'track.csv'), ['t', 'gt_x', 'gt_y', 'gt_th', 'est_x', 'est_y', 'est_th'], rows)
        a = np.array(rows)
        res = {'cpu_pct': round(cpu, 2), 'methods': {}}
        if method == 'EMRA_L':
            dec = next((ts - t0 for ts, s in p.states if s == 'LOCALIZED'), None)
            m = metrics.loc_metrics(a[:, 0], a[:, 4:7], a[:, 1:4], dec, EMRA_CAP_S)
            st = p.status
            m.update(cpu_pct=res['cpu_pct'], searches=len(st), search_ms_first=st[0][1]['search_ms'] if st else None,
                     score=st[-1][1]['score'] if st else None, ratio=st[-1][1]['ratio'] if st else None,
                     final_state=p.states[-1][1] if p.states else None)
            res['methods']['EMRA_L'] = m
        else:
            covs = [(r[0] - t0, r[4], r[5], r[6]) for r in p.amcl if r[0] >= t0]
            dec = metrics.amcl_declared(covs)
            for name, c in (('AMCL_G', AMCL_STILL_S), ('AMCL_GS', AMCL_TOTAL_S)):
                m = metrics.loc_metrics(a[:, 0], a[:, 4:7], a[:, 1:4], dec, c)
                m['cpu_pct'] = res['cpu_pct']
                res['methods'][name] = m
        self.stop_stack()
        main = res['methods'].get('EMRA_L') or res['methods']['AMCL_GS']
        res.update({k: main[k] for k in ('success_10_5', 't_first_correct_s', 'err_xy_m')})
        return res


class Navigate(Executor):
    """C1 / C2 / F1 (NavigateToPose with one configuration) and L3 (the same with a kidnap)."""

    def run(self, t, rundir):
        from nav2_msgs.action import NavigateToPose
        p = self.probe
        start, goal, env = t['start'], t['goal'], self.world
        stack_name, ctrl = t.get('stack'), t.get('controller')
        if stack_name:
            loc_name, pl, sm, ct = configs.STACKS[stack_name]
        else:
            loc_name, pl, sm, ct = 'AMCL', 'NAVFN', 'NONE', ctrl
        known = start if loc_name == 'AMCL' else None
        self.noise_setup(env)
        self.place(start)
        params, bt = configs.build(localizer=loc_name, planner=pl, smoother=sm, controller=ct, seed=t['seed'], initial_pose=known)
        cfg = configs.write(params, os.path.join(rundir, 'nav2.yaml'))
        self.launch(lambda: self.stack.wait_active(['map_server', 'controller_server', 'planner_server', 'smoother_server',
                                                    'bt_navigator', 'velocity_smoother'], 90.0),
                    rundir, cfg, geom.map_yaml_of(env), loc='emra' if loc_name == 'EMRA_L' else 'amcl', nav=True, bt=bt or '')
        ac = p.ActionClient(p, NavigateToPose, 'navigate_to_pose')
        if not ac.wait_for_server(timeout_sec=20):
            raise TimeoutError('navigate_to_pose action server missing')
        w0, localized = time.time(), False
        while time.time() - w0 < 30:
            p.spin(0.05)
            e = p.estimate()
            if loc_name == 'EMRA_L':
                localized = any(s == 'LOCALIZED' for _, s in p.states) and math.isfinite(e[0])
            else:
                if time.time() - w0 > 1.0 and not p.amcl:
                    p.call_nowait('/request_nomotion_update')
                localized = math.isfinite(e[0])
            if localized:
                break
        t_ready = time.time() - self.stack.t_launch_wall
        if not localized:                                # a result of the method, not a harness error
            self.stop_stack()
            return {'success': False, 'collision': False, 'reason': 'not_localized', 'ttg_s': None, 't_ready_s': None}
        p.sim_sleep(2.0)
        bag = None
        if t.get('bag'):
            bag = rosio.Proc(['ros2', 'bag', 'record', '-o', os.path.join(rundir, 'bag'), '--use-sim-time', '/clock', '/scan', '/tf',
                              '/tf_static', '/odometry/filtered', '/amcl_pose'], os.path.join(rundir, 'bag.log'))
        rows, obst_rows, loc_rows = [], [], []
        t0 = p.now()
        goal_t = t0 + float(t.get('still_s', 0.0))
        kidnap = {'t': None, 'pose': None}
        obstacle = {'state': 'wait' if t.get('obstacle') else 'none', 'plan': None}
        gh = result = None
        resends, next_resend = 0, 0.0
        recoveries = [0]
        cpu0 = ccpu0 = lcpu0 = wall_goal = None
        next_s, wall_guard = 0.0, time.time()
        cap = t['cap_s']
        ttg = None
        try:
            while True:
                p.spin(0.003)
                now = p.now()
                if time.time() - wall_guard > 3 * (cap + float(t.get('still_s', 0))) + 60:
                    raise TimeoutError('wall clock guard: simulation time is not advancing')
                if gh is None and now >= goal_t:
                    msg = NavigateToPose.Goal()
                    msg.pose.header.frame_id = 'map'
                    msg.pose.pose.position.x, msg.pose.pose.position.y = float(goal[0]), float(goal[1])
                    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(goal[2] / 2), math.cos(goal[2] / 2)
                    p.plans.clear()
                    f = ac.send_goal_async(msg, feedback_callback=lambda fb: recoveries.__setitem__(0, max(recoveries[0], fb.feedback.number_of_recoveries)))
                    while not f.done():
                        p.spin(0.01)
                        if time.time() - wall_guard > 3 * cap + 90:
                            raise TimeoutError('goal was never answered')
                    gh = f.result()
                    if not gh.accepted:
                        raise RuntimeError('goal rejected')
                    result = gh.get_result_async()
                    goal_t, wall_goal = p.now(), time.time()
                    cpu0, ccpu0 = rosio.cpu_seconds(rosio.CPU_NAV), rosio.cpu_seconds(['lib/nav2_controller/controller_server'])
                    lcpu0 = rosio.cpu_seconds(CPU_LOC[loc_name])
                if now - t0 >= next_s:
                    next_s += 0.05
                    rel = now - t0
                    est = p.estimate()
                    rows.append((rel, *p.gt, *est, p.v if gh else 0.0, p.w if gh else 0.0))
                    ob = self.backend.obstacle_xy() if obstacle['state'] in ('moving', 'done') else None
                    obst_rows.append((ob[0], ob[1], worlds.OBSTACLE_RADIUS) if ob and ob[0] < 15 else (float('nan'),) * 3)
                    self.obstacle_logic(t, obstacle, goal, env, now, gh is not None)
                    if t.get('kidnap') and gh is not None:
                        self.kidnap_logic(t, kidnap, rows, rel)
                if result is not None and result.done():
                    if not t.get('kidnap'):
                        ttg = p.now() - goal_t
                        break
                    # kidnap runs keep observing the localizer for the whole window; Nav2 usually gives up after the
                    # teleport, so the goal is sent again (a robot that carries on with its task)
                    if kidnap['t'] is None:
                        raise RuntimeError('the goal ended before the kidnap was triggered')
                    if now >= next_resend:
                        next_resend, resends = now + 3.0, resends + 1
                        f = ac.send_goal_async(msg)
                        w = time.time()
                        while not f.done() and time.time() - w < 3.0:
                            p.spin(0.01)
                        if f.done() and f.result().accepted:
                            gh, result = f.result(), f.result().get_result_async()
                if gh is not None:
                    if t.get('kidnap'):
                        if kidnap['t'] is not None and now - t0 - kidnap['t'] > KIDNAP_CAP:
                            break
                        if kidnap['t'] is not None and recovered(rows, kidnap['t'], 4.0):
                            break
                        if kidnap['t'] is None and now - goal_t > cap:
                            break
                    elif now - goal_t > cap:
                        break
            wall = max(time.time() - wall_goal, 1e-3) if wall_goal else 1.0
            cpu_total = 100.0 * (rosio.cpu_seconds(rosio.CPU_NAV) - cpu0) / wall
            cpu_ctrl = 100.0 * (rosio.cpu_seconds(['lib/nav2_controller/controller_server']) - ccpu0) / wall
            cpu_loc = 100.0 * (rosio.cpu_seconds(CPU_LOC[loc_name]) - lcpu0) / wall
        finally:
            if bag:
                bag.stop()
            self.backend.move_obstacle((0.0, 0.0))
        status = result.result().status if result is not None and result.done() else 0
        if result is not None and not result.done():
            gh.cancel_goal_async()
            p.spin(0.3)
        rel_goal = goal_t - t0
        save_csv(os.path.join(rundir, 'track.csv'), ['t', 'gt_x', 'gt_y', 'gt_th', 'est_x', 'est_y', 'est_th', 'cmd_v', 'cmd_w'], rows)
        cyc = [(ts - t0, ms, cpu, failed) for ts, ms, cpu, failed in p.cycles if ts >= goal_t]
        save_csv(os.path.join(rundir, 'cycles.csv'), ['t', 'wall_ms', 'thread_cpu_ms', 'failed'], cyc)
        if p.plans:
            json.dump({'goal': goal, 'start': start, 'plan': p.plans[0][1]}, open(os.path.join(rundir, 'plan.json'), 'w'))
        a = np.array(rows)
        move = a[a[:, 0] >= rel_goal]
        res = {'goal_t': rel_goal, 'recoveries': recoveries[0], 'action_status': status, 't_ready_s': round(t_ready, 2),
               'cpu_total_pct': round(cpu_total, 1), 'cpu_pct': round(cpu_ctrl, 1), 'loc_cpu_pct': round(cpu_loc, 1),
               'localizer': loc_name, 'planner': pl, 'smoother': sm, 'controller': ct}
        if t.get('kidnap'):
            if kidnap['t'] is None:
                raise RuntimeError('the kidnap was never triggered (robot did not move?)')
            det = next((ts - t0 for ts, s in p.states if s == 'LOST' and ts - t0 >= kidnap['t']), None)
            res.update(kidnap_t=kidnap['t'], kidnap_pose=kidnap['pose'], goal_resends=resends,
                       **metrics.kidnap_metrics(a[:, 0], a[:, 4:7], a[:, 1:4], kidnap['t'], det, KIDNAP_CAP))
            if loc_name == 'AMCL':
                res['detected'], res['t_detect_s'] = None, None          # AMCL reports no kidnap detection
        else:
            ob = np.array(obst_rows)[a[:, 0] >= rel_goal] if t.get('obstacle') else None
            res.update(metrics.nav_metrics(move, geom.blocks_of(env), status == 4, ttg, cap, ob))
            res['reason'] = 'none' if res['success'] else ('collision' if res['collision'] else 'timeout' if res['timeout'] else f'status_{status}')
            res.update(metrics.cycle_stats([c[1] for c in cyc], configs.CONTROLLER_HZ))
            res.update(metrics.tracking_metrics(a[:, 0], a[:, 4:7], a[:, 1:4], rel_goal))
            am = [r[0] for r in p.amcl if r[0] >= goal_t]
            res['rate_hz'] = round((len(am) - 1) / (am[-1] - am[0]), 2) if len(am) > 2 and am[-1] > am[0] else None
        if t.get('obstacle'):
            if obstacle['state'] == 'wait':
                res['obstacle_triggered'] = False
            save_csv(os.path.join(rundir, 'obstacle.csv'), ['x', 'y', 'r'], obst_rows)
        self.stop_stack()
        return res

    def obstacle_logic(self, t, ob, goal, env, now, active):
        """The cylinder crosses the planned path: triggered by the robot's progress along its FIRST plan, so that both
        reach the crossing point together at nominal speed."""
        p = self.probe
        if ob['state'] == 'wait' and active and p.plans:
            if ob['plan'] is None:
                ob['plan'] = crossing(p.plans[0][1], geom.blocks_of(env))
            c = ob['plan']
            d = np.hypot(c['path'][:, 0] - p.gt[0], c['path'][:, 1] - p.gt[1])
            if c['s'][int(d.argmin())] >= c['s_trigger']:
                self.backend.place_obstacle(c['start'])
                self.backend.move_obstacle(c['vel'])
                ob.update(state='moving', until=now + c['duration'])
        elif ob['state'] == 'moving' and now >= ob['until']:
            self.backend.move_obstacle((0.0, 0.0))
            self.backend.place_obstacle((20.0, 20.0))
            ob['state'] = 'done'

    def kidnap_logic(self, t, k, rows, rel):
        p = self.probe
        if k['t'] is not None:
            return
        a = np.array([r[1:3] for r in rows])
        if metrics.path_length(a) >= t['kidnap_after_m']:
            cands = geom.sample_poses(self.world, 200, t['kidnap_seed'])
            pose = next(c for c in cands if math.hypot(c[0] - p.gt[0], c[1] - p.gt[1]) >= 1.5)
            self.backend.teleport(pose)
            k['t'], k['pose'] = rel, pose


def recovered(rows, kidnap_t, hold):
    """True when the estimate has been correct for the last `hold` seconds after the kidnap (ends the run early)."""
    if not rows or rows[-1][0] - kidnap_t < hold:
        return False
    tail = np.array([r for r in rows[-int(hold / 0.05) - 2:] if r[0] > rows[-1][0] - hold and r[0] > kidnap_t])
    if len(tail) < 10:
        return False
    return bool(metrics.within(*metrics.pose_errors(tail[:, 4:7], tail[:, 1:4]), metrics.TIGHT).all())


def crossing(plan, blocks, frac=0.6, lead_m=1.0, v_robot=configs.V_MAX, speed=worlds.OBSTACLE_SPEED):
    path = metrics.resample(np.array(plan), 0.05)
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(path, axis=0).T))])
    s_cross = max(frac * s[-1], min(lead_m + 0.2, s[-1]))
    i = int(np.searchsorted(s, s_cross).clip(2, len(s) - 3))
    tang = path[i + 2] - path[i - 2]
    tang = tang / np.linalg.norm(tang)
    lead = lead_m / v_robot * speed                            # obstacle distance to the crossing point at the trigger
    best = None
    for sign in (1.0, -1.0):                                   # come from the side with more open space
        n = sign * np.array([-tang[1], tang[0]])
        free = next((d for d in np.arange(0.05, lead + 1e-9, 0.05) if geom.dist_to_boxes(path[i] + d * n, blocks)[0] < 0.05), lead)
        if best is None or free > best[0]:
            best = (free, n)
    n = best[1]
    return {'path': path, 's': s, 's_trigger': float(max(0.0, s[i] - lead_m)), 'cross': path[i].tolist(),
            'start': (path[i] + lead * n).tolist(), 'vel': (-speed * n).tolist(), 'duration': float(2 * lead / speed)}
