#!/usr/bin/env python3
"""Code shared by run_nav_trials_sim.py (Gazebo) and the real-robot run_trial.py (Task 2): footprint collision test,
failure classification, rosbag start/stop, result.json writing."""
import csv, json, math, os, signal, subprocess, time
import numpy as np

FOOT_L, FOOT_W = 0.345, 0.305          # chassis (robot.yaml on the real robot)
BAG_TOPICS_SIM = ['/plan', '/odometry/filtered', '/agrobot_base_controller/odom', '/amcl_pose', '/cmd_vel', '/scan', '/tf', '/tf_static',
                  '/navigate_to_pose/_action/status', '/behavior_tree_log', '/clock', '/gt/pose_info', '/initialpose']

def load_blocks(env):
    rows = list(csv.DictReader(open(os.path.expanduser(f'~/emra_results/env_{env}/blocks.csv'))))
    return np.array([[float(r['x_m']), float(r['y_m']), float(r['length_m']), float(r['width_m'])] for r in rows])   # axis-aligned

def min_gap_to_blocks(track, blocks, pad=0.0):
    """Smallest signed 'overlap' margin over the track: negative/zero = the (padded) chassis rectangle overlaps an axis-aligned box.
    track: Nx3 (x, y, yaw). Separating-axis test; returns the minimum over samples of max over axes of the separation (m)."""
    hl, hw = FOOT_L / 2 + pad, FOOT_W / 2 + pad
    best = np.inf
    for x, y, th in track:
        c, s = math.cos(th), math.sin(th)
        ax = np.array([[1, 0], [0, 1], [c, s], [-s, c]])                    # candidate separating axes
        d = blocks[:, :2] - np.array([x, y])                                   # box centre relative to robot centre
        sep = np.full(len(blocks), -np.inf)
        for a in ax:
            r_robot = hl * abs(a[0] * c + a[1] * s) + hw * abs(-a[0] * s + a[1] * c)
            r_box = 0.5 * blocks[:, 2] * abs(a[0]) + 0.5 * blocks[:, 3] * abs(a[1])
            sep = np.maximum(sep, np.abs(d @ a) - r_robot - r_box)
        best = min(best, float(sep.min()))
    return best

def classify(status, error_code, timed_out, collided, recoveries, loc_err_max, planner_failed):
    """failure_reason in {none, collision, timeout, recovery_loop, localization_lost, planner_fail, other:<text>}"""
    if status == 4 and not collided and not timed_out: return 'none'
    if collided: return 'collision'
    if timed_out: return 'timeout'
    if loc_err_max is not None and loc_err_max > 0.5: return 'localization_lost'
    if planner_failed or 200 <= (error_code or 0) < 300: return 'planner_fail'
    if recoveries >= 3: return 'recovery_loop'
    return f'other:status={status},error_code={error_code}'

def start_bag(outdir, topics):
    os.makedirs(os.path.dirname(outdir), exist_ok=True)
    return subprocess.Popen(['ros2', 'bag', 'record', '-o', outdir, *topics], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)

def stop_bag(proc, timeout=15):
    if proc is None: return
    try: os.killpg(os.getpgid(proc.pid), signal.SIGINT)
    except ProcessLookupError: return
    try: proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired: os.killpg(os.getpgid(proc.pid), signal.SIGKILL)

def write_result(path, d):
    d = dict(d); d['timestamp'] = time.strftime('%Y-%m-%dT%H:%M:%S')
    json.dump(d, open(path, 'w'), indent=1, default=float)
