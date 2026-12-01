#!/usr/bin/env python3
"""session.py --env A | B | AB   The autonomous Task 2 loop. ONE process, ONE running Nav2: the map is switched with the map_server
load_map service, planners are chosen per goal by BT, so nothing is relaunched between trials or between environments.
Operator input (type the letter + Enter): p = pause before the next move, c = contact seen, i = interference (trial invalid), x = abort the current run."""
import argparse, json, os, sys, time
import rclpy
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from real_lib import *
from real_trial import run_trial
PROG = f'{ROOT}/raw/R1/progress.json'
PL = ROBOT['planner_ids']; SCHED = ROBOT['schedule']; BASE = {'A': 0, 'B': 10}

def load_prog():
    if os.path.exists(PROG): return json.load(open(PROG))
    return {'current_map': None, 'A': {'valid': 0, 'next_slot': 0, 'warmup': False, 'log': []}, 'B': {'valid': 0, 'next_slot': 0, 'warmup': False, 'log': []}}
def save_prog(p): os.makedirs(os.path.dirname(PROG), exist_ok=True); json.dump(p, open(PROG, 'w'), indent=1)
def note(msg):
    with open(f'{ROOT}/NOTES.md', 'a') as f: f.write(f'- [real {time.strftime("%Y-%m-%d %H:%M")}] {msg}\n')
def box(lines, ch='='):
    w = max(len(l) for l in lines) + 4; print('\n' + ch * w); [print(f'{ch} {l.ljust(w - 4)} {ch}') for l in lines]; print(ch * w + '\n')
def counts(p): return ' | '.join(f"Env {e}: {p[e]['valid']}/10 valid trials" for e in 'AB') + f"  |  overall {p['A']['valid'] + p['B']['valid']}/20"
def wait_enter(msg):
    beep(2); return input(f'\n>>> {msg}  [Enter] ')
def pause_point(node):
    paused = any(k == 'p' for k in Keys.poll())
    while paused:
        print('PAUSED - the robot will not move. Type p + Enter to resume.', flush=True); node.spin_for(1.0)
        paused = not any(k == 'p' for k in Keys.poll())

def prepare_env(node, env, p):
    box([f'ENVIRONMENT {env} - setup', counts(p)])
    if p['current_map'] != env:
        print(f'loading map_real of Env {env} into the running map_server (no relaunch) ...')
        if not node.load_map(env): sys.exit('load_map failed - is the map_server running (real_nav_ctl.sh status)?')
        p['current_map'] = env; save_prog(p); node.spin_for(3.0); node.clear_costmaps()
    q = queries(env)['q1']['start']
    box([f'The arena must be Env {env} now, and the robot must stand at S1 (approximately):', f'S1 = x {q[0]:.2f} m, y {q[1]:.2f} m, heading {math.degrees(q[2]):.0f} deg (map frame)',
         'Someone must stand next to the e-stop for the whole session.'], '-')
    wait_enter('Arena ready, robot at S1, e-stop attended? Press Enter to localize')
    if not localize(node, env):
        box(['AMCL did not converge.', 'Give ONE rough 2D Pose Estimate (RViz/Foxglove -> /initialpose) at S1, then press Enter.']); wait_enter('pose given?'); node.spin_for(3.0)
        if not node.sigma_ok(): sys.exit('still not localized')
    r = map_check(node, env)
    print(f"map_check: median {100*r['median_m']:.1f} cm, p90 {100*r['p90_m']:.1f} cm, unmapped clutter {r['pct_over_10cm']:.0f}% -> {r['status'].upper()}")
    if r['status'] == 'stop':
        box([f"STOP: map residual {100*r['median_m']:.1f} cm > 10 cm.", 'Move the blocks back to match the map, or tell Shreyash (re-map).']); note(f"Env {env}: map_check median {100*r['median_m']:.1f} cm (> 10 cm): session stopped")
        if input('Type "go" to continue anyway (logged), anything else to quit: ').strip().lower() != 'go': sys.exit(1)
        note(f'Env {env}: continued despite residual > 10 cm (operator decision)')
    elif r['status'] == 'warn': note(f"Env {env}: map_check median {100*r['median_m']:.1f} cm (5-10 cm), continued")
    return r

def run_env(node, env, p):
    mc = prepare_env(node, env, p); E = p[env]
    if not E['warmup']:
        box([f'Env {env}: one UNRECORDED warm-up run per planner (NavFn, AS-EMRA) - not counted'])
        for pl in ('N', 'E'):
            pause_point(node); r = reposition(node, env)
            if not r['ok']: beep(3); wait_enter('reposition failed - fix the robot position, then Enter'); continue
            run_trial(node, env, PL[pl], 0, record=False)
        E['warmup'] = True; save_prog(p)
    sched = SCHED[env]
    while E['valid'] < 10:
        slot = E['next_slot']; N = BASE[env] + slot + 1; pl = PL[sched[slot]]
        box([f'ENV {env}   trial {slot + 1} of 10   (overall trial {N} of 20)', f'planner: {pl}', counts(p), f"failures so far in Env {env}: {sum(1 for x in E['log'] if not x['success'])}"])
        pause_point(node); r = reposition(node, env)
        print(f"reposition: {'OK' if r['ok'] else 'FAILED'}  {100*r['err_xy']:.1f} cm, {r['err_yaw_deg']:.1f} deg, {r['time_s']:.0f} s")
        if not r['ok']:
            box(['Reposition did not reach S1 within 5 cm / 5 deg after 2 attempts.', 'Move the robot to S1 by hand (or fix whatever blocks it), then press Enter.']); wait_enter('robot at S1?'); node.spin_for(2.0); node.clear_costmaps(); continue
        d = run_trial(node, env, pl, N, extra_notes=f"map_check {mc['status']}")
        if d is None: print('trial did not start (precondition); retrying the slot'); node.clear_costmaps(); node.spin_for(2.0); continue
        if not d['valid']: note(f'Env {env} trial {N} ({pl}) marked INVALID by the operator (interference) - slot repeated'); print('trial invalid - slot repeated'); continue
        E['log'].append(dict(trial=N, planner=pl, success=d['success'], reason=d['failure_reason'], time=d['time_to_goal_s'], contact=d['contact_suspected'] or d['contact_operator']))
        E['valid'] += 1; E['next_slot'] += 1; save_prog(p)
        print(f"RESULT trial {N}: {'SUCCESS' if d['success'] else 'FAILURE (' + d['failure_reason'] + ')'}  time {d['time_to_goal_s']:.1f} s  length {d['exec_length_m']:.2f} m  clearance {d['exec_clear_min_m']}  recoveries {d['recoveries_count']}  route {d['route_class']}")
        if not d['success']:
            print('failure counts as a trial. Clearing costmaps; 10 s pause - type p+Enter now to stop the session from moving.'); node.clear_costmaps(); node.spin_for(10.0)
    rows = E['log']; by = {}
    for x in rows: by.setdefault(x['planner'], []).append(x)
    lines = [f'ENV {env} COMPLETE: {E["valid"]}/10 valid trials']
    for pl, xs in by.items(): lines.append(f"{pl}: {sum(x['success'] for x in xs)}/{len(xs)} success, contacts {sum(x['contact'] for x in xs)}, mean time {sum(x['time'] for x in xs)/len(xs):.1f} s")
    box(lines)

if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--env', default='AB'); a = ap.parse_args()
    rclpy.init(); node = Real()
    if not node.nav.wait_for_server(timeout_sec=20): sys.exit('navigate_to_pose not available - start Nav2 first: scripts/real/real_nav_ctl.sh start A')
    node.wait_data(); p = load_prog()
    for i, env in enumerate(a.env):
        if p[env]['valid'] >= 10: print(f'Env {env} already complete ({p[env]["valid"]}/10)'); continue
        if i > 0 or (a.env == 'B' and p['A']['valid'] >= 10):
            box([f'ENV A IS COMPLETE ({p["A"]["valid"]}/10).', 'NOW: rearrange the arena into Env B (blocks as in env_B/world layout), place the robot near S1 of Env B.', 'Nav2 stays running - do NOT relaunch anything.'])
        run_env(node, env, p)
    box(['ALL REQUESTED ENVIRONMENTS DONE', counts(p), 'Next: scripts/real/bench_onboard.sh (planner latency on the Pi), then analyze_real.py on the PC.'])
