#!/usr/bin/env python3
"""Shared code for the Task 2 real-robot scripts: one rclpy node that stays alive for a whole session (no relaunching of Nav2)."""
import json, math, os, select, subprocess, sys, threading, time
import numpy as np, yaml
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap, LoadMap
from nav_msgs.msg import Path
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener

ROOT = os.path.expanduser('~/emra_results')
HERE = os.path.dirname(os.path.abspath(__file__))
ROBOT = yaml.safe_load(open(f'{HERE}/robot.yaml'))

def beep(n=1):
    for _ in range(n): sys.stdout.write('\a'); sys.stdout.flush(); time.sleep(0.25)
def yaw_of(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
def wrap(a): return (a + math.pi) % (2 * math.pi) - math.pi
def queries(env): return yaml.safe_load(open(f'{ROOT}/env_{env}/queries.yaml'))
def plugin_commit():
    try: return open(f'{ROOT}/PLUGIN_COMMIT').read().strip()
    except OSError: return 'unknown'

class Keys:
    """single-line operator commands typed during waits (type the letter and Enter): p = pause toggle, c = contact seen, x = abort run"""
    @staticmethod
    def poll():
        out = []
        while sys.stdin and sys.stdin.isatty() and select.select([sys.stdin], [], [], 0)[0]:
            out.append(sys.stdin.readline().strip().lower())
        return out

class Real(Node):
    def __init__(self):
        super().__init__('emra_real')
        self.amcl = None; self.sig = (9.0, 9.0, 9.0); self.amcl_t = 0.0
        self.scan = None; self.scan_t = 0.0
        self.rec = False; self.buf = {'amcl': [], 'cmd': [], 'scan': []}; self.plans = []
        self.tf = Buffer(); TransformListener(self.tf, self)
        self.create_subscription(PoseWithCovarianceStamped, ROBOT['topics']['amcl_pose'], self._amcl, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(LaserScan, ROBOT['topics']['scan'], self._scan, qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel', self._cmd, 10)
        self.create_subscription(Path, ROBOT['topics']['plan'], self._plan, 10)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, ROBOT['topics']['initialpose'], 10)
        self.vel_pub = self.create_publisher(Twist, ROBOT['topics']['cmd_vel_in'], 10)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.set_cli = self.create_client(SetParameters, '/planner_server/set_parameters')
        self.clr = [self.create_client(ClearEntireCostmap, f'/{n}_costmap/clear_entirely_{n}_costmap') for n in ('global', 'local')]
        self.load_cli = self.create_client(LoadMap, '/map_server/load_map')
        self.reinit_cli = self.create_client(Empty, '/reinitialize_global_localization')

    # ---- callbacks
    def now(self): return time.time()
    def _amcl(self, m):
        p = m.pose.pose; c = m.pose.covariance; self.amcl = (p.position.x, p.position.y, yaw_of(p.orientation)); self.amcl_t = self.now()
        self.sig = (math.sqrt(max(c[0], 0)), math.sqrt(max(c[7], 0)), math.sqrt(max(c[35], 0)))
        if self.rec: self.buf['amcl'].append((self.now(), *self.amcl, *self.sig))
    def _scan(self, m):
        self.scan = m; self.scan_t = self.now()
        if self.rec: self.buf['scan'].append((self.now(), np.array(m.ranges, np.float32)))
    def _cmd(self, m):
        if self.rec: self.buf['cmd'].append((self.now(), m.linear.x, m.angular.z))
    def _plan(self, m):
        if self.rec and m.poses: self.plans.append((self.now(), np.array([[p.pose.position.x, p.pose.position.y] for p in m.poses])))

    # ---- helpers
    def spin_for(self, s):
        t0 = time.time()
        while time.time() - t0 < s: rclpy.spin_once(self, timeout_sec=0.05)
    def wait(self, fut, timeout):
        t0 = time.time()
        while not fut.done() and time.time() - t0 < timeout: rclpy.spin_once(self, timeout_sec=0.05)
        return fut.done()
    def sigma_ok(self):
        # an all-zero covariance is AMCL's un-updated initial pose, not a converged filter
        return self.amcl is not None and max(self.sig) > 1e-4 and self.sig[0] < ROBOT['amcl_sigma']['xy_m'] and self.sig[1] < ROBOT['amcl_sigma']['xy_m'] and self.sig[2] < ROBOT['amcl_sigma']['yaw_rad']
    def stop(self):
        for _ in range(3): self.vel_pub.publish(Twist()); self.spin_for(0.05)
    def set_initial_pose(self, x, y, yaw, sxy=0.05, syaw=0.05):
        m = PoseWithCovarianceStamped(); m.header.frame_id = 'map'; m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = x, y; m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m.pose.covariance[0] = m.pose.covariance[7] = sxy ** 2; m.pose.covariance[35] = syaw ** 2
        for _ in range(3): self.init_pub.publish(m); self.spin_for(0.2)
    def clear_costmaps(self):
        for c in self.clr:
            if c.wait_for_service(timeout_sec=3): self.wait(c.call_async(ClearEntireCostmap.Request()), 5)
    def set_param(self, name, value):
        t = {bool: ParameterType.PARAMETER_BOOL, int: ParameterType.PARAMETER_INTEGER, float: ParameterType.PARAMETER_DOUBLE, str: ParameterType.PARAMETER_STRING}[type(value)]
        pv = ParameterValue(type=t); setattr(pv, {bool: 'bool_value', int: 'integer_value', float: 'double_value', str: 'string_value'}[type(value)], value)
        f = self.set_cli.call_async(SetParameters.Request(parameters=[Parameter(name=name, value=pv)])); self.wait(f, 5)
        return f.done() and f.result().results[0].successful
    def load_map(self, env):
        """switch the map of the RUNNING map_server (no relaunch); AMCL and both costmaps follow /map"""
        self.load_cli.wait_for_service(timeout_sec=5)
        r = LoadMap.Request(); r.map_url = f'{ROOT}/env_{env}/map_real.yaml'
        f = self.load_cli.call_async(r); self.wait(f, 10)
        return f.done() and f.result().result == LoadMap.Response.RESULT_SUCCESS
    def lidar_in_base(self):
        t = self.tf.lookup_transform(ROBOT['frames']['base'], self.scan.header.frame_id, rclpy.time.Time())
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)
    def lidar_in_map(self):
        t = self.tf.lookup_transform('map', self.scan.header.frame_id, rclpy.time.Time())
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)
    def wait_data(self, timeout=15):
        t0 = time.time()
        while time.time() - t0 < timeout and (self.amcl is None or self.scan is None): rclpy.spin_once(self, timeout_sec=0.1)
        return self.amcl is not None and self.scan is not None

# ---------- geometry of the beams vs the chassis ----------
def beam_geometry(scan, lidar_in_base):
    """per-beam unit direction in the base frame and the distance from the lidar to the chassis outline along that beam"""
    n = len(scan.ranges); ang = scan.angle_min + scan.angle_increment * np.arange(n); lx, ly, lyaw = lidar_in_base
    th = ang + lyaw; dx, dy = np.cos(th), np.sin(th)
    hl, hw = ROBOT['footprint']['length_m'] / 2, ROBOT['footprint']['width_m'] / 2
    with np.errstate(divide='ignore', invalid='ignore'):
        tx = np.where(dx > 0, (hl - lx) / dx, np.where(dx < 0, (-hl - lx) / dx, np.inf)); ty = np.where(dy > 0, (hw - ly) / dy, np.where(dy < 0, (-hw - ly) / dy, np.inf))
    return dx, dy, np.minimum(tx, ty), th          # exit distance of the ray from the (unpadded) rectangle

def beam_clearance(ranges, bound):
    r = np.asarray(ranges, float); ok = np.isfinite(r) & (r > 0.05); return np.where(ok, r - bound, np.inf)

# ---------- map_check ----------
def map_residuals(node, env, window=None):
    m = yaml.safe_load(open(f'{ROOT}/env_{env}/map_real.yaml')); from PIL import Image
    pgm = np.flipud(np.array(Image.open(f"{ROOT}/env_{env}/{m['image']}"))); res = m['resolution']; ox, oy = m['origin'][:2]
    rr, cc = np.nonzero((255.0 - pgm) / 255.0 > m['occupied_thresh']); occ = np.stack([ox + (cc + .5) * res, oy + (rr + .5) * res], 1)
    pts = []; t0 = time.time(); last = None; window = window or ROBOT['map_check']['window_s']
    while time.time() - t0 < window:
        rclpy.spin_once(node, timeout_sec=0.05)
        if node.scan is not last and node.scan is not None:
            last = node.scan; s = last; r = np.array(s.ranges); a = s.angle_min + s.angle_increment * np.arange(len(r))
            ok = np.isfinite(r) & (r > 0.2) & (r < ROBOT['map_check']['max_range_m'])
            try: lx, ly, lyaw = node.lidar_in_map()
            except Exception: continue
            pts.append(np.stack([lx + r[ok] * np.cos(a[ok] + lyaw), ly + r[ok] * np.sin(a[ok] + lyaw)], 1))
    if not pts: return None
    P = np.concatenate(pts); h = res / 2
    d = np.array([np.min(np.hypot(np.maximum(np.abs(occ[:, 0] - p[0]) - h, 0), np.maximum(np.abs(occ[:, 1] - p[1]) - h, 0))) for p in P[::2]])
    return dict(median_m=float(np.median(d)), p90_m=float(np.percentile(d, 90)), pct_over_10cm=float(100 * np.mean(d > 0.10)), n_points=int(len(d)))

def map_check(node, env, save=True, window=None):
    r = map_residuals(node, env, window)
    if r is None: return dict(status='no_data')
    med = r['median_m']; r['status'] = 'ok' if med <= ROBOT['map_check']['ok_median_m'] else ('warn' if med <= ROBOT['map_check']['warn_median_m'] else 'stop')
    r['timestamp'] = time.strftime('%Y%m%dT%H%M%S'); r['env'] = env
    if save: json.dump(r, open(f"{ROOT}/env_{env}/map_check_{r['timestamp']}.json", 'w'), indent=1)
    return r

# ---------- free space around the chassis (before any in-place rotation) ----------
def external_clearance(node):
    """distance from the chassis centre to the nearest scan point that is not part of the robot (m)"""
    lx, ly, lyaw = node.lidar_in_base(); s = node.scan; r = np.array(s.ranges, float); a = s.angle_min + s.angle_increment * np.arange(len(r))
    ok = np.isfinite(r) & (r > 0.12); px, py = lx + r * np.cos(a + lyaw), ly + r * np.sin(a + lyaw)
    own = (np.abs(px) <= ROBOT['footprint']['length_m'] / 2 + 0.01) & (np.abs(py) <= ROBOT['footprint']['width_m'] / 2 + 0.01)
    rad = np.hypot(px, py); rad = np.where(ok & ~own, rad, np.inf)
    return float(rad.min())
SPIN_MIN_CLEAR = 0.31     # chassis circumscribed radius 0.23 m + 8 cm

# ---------- localization ----------
def localize(node, env, log=print, force=False):
    """Localize with the REPO'S OWN script agrobot_navigation/global_localizer.py (scatter particles, spin, monitor covariance).
    No pose is guessed or published here. Skips only if AMCL already reports a converged covariance AND the scan matches the map."""
    if not node.wait_data(20): log('no AMCL pose / scan yet'); return False
    if not force and node.sigma_ok():
        r = map_residuals(node, env, 1.5)
        if r and r['median_m'] <= ROBOT['map_check']['warn_median_m']: log(f"AMCL already converged and the scan matches the map ({100*r['median_m']:.1f} cm)"); return True
    log('running agrobot_navigation global_localizer.py (the robot will spin in place) ...')
    rc = subprocess.run(['ros2', 'run', 'agrobot_navigation', 'global_localizer.py'], timeout=240).returncode
    node.spin_for(2.0)
    log(f'global_localizer exit code {rc}')
    return rc == 0 and node.sigma_ok()

# ---------- navigation ----------
def navigate(node, goal, bt, timeout, key_cb=None, goal_yaw=0.0):
    """returns dict(status, error_code, recoveries, timed_out, operator_abort)"""
    g = NavigateToPose.Goal(); g.pose.header.frame_id = 'map'; g.pose.pose.position.x, g.pose.pose.position.y = goal[0], goal[1]
    g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(goal_yaw / 2), math.cos(goal_yaw / 2); g.behavior_tree = bt
    rec = [0]
    def fb(m): rec[0] = max(rec[0], m.feedback.number_of_recoveries)
    f = node.nav.send_goal_async(g, feedback_callback=fb); node.wait(f, 10); gh = f.result()
    out = dict(status=6, error_code=900, recoveries=0, timed_out=False, operator_abort=False)
    if gh is None or not gh.accepted: return out
    rf = gh.get_result_async(); t0 = time.time()
    while not rf.done():
        rclpy.spin_once(node, timeout_sec=0.05)
        if key_cb and key_cb(): out['operator_abort'] = True
        if out['operator_abort'] or time.time() - t0 > timeout:
            out['timed_out'] = not out['operator_abort']; node.wait(gh.cancel_goal_async(), 10); node.stop(); out.update(status=5, recoveries=rec[0]); return out
    r = rf.result(); out.update(status=int(r.status), error_code=int(r.result.error_code), recoveries=rec[0]); return out

def bt_path(name): return f'{ROOT}/configs/bt_real/navigate_to_pose_{name}.xml'

def pose_err(node, env):
    q = queries(env)['q1']['start']; x, y, yaw = node.amcl
    return math.hypot(x - q[0], y - q[1]), abs(math.degrees(wrap(yaw - q[2])))

def at_start(node, env):
    e, a = pose_err(node, env); return e <= ROBOT['start_tolerance']['xy_m'] and a <= ROBOT['start_tolerance']['yaw_deg'] and node.sigma_ok(), e, a

def reposition(node, env, log=print):
    """drive to S1 with the REPOSITION BT (ASEMRA planner + precise goal checker), then align yaw; not recorded"""
    s = queries(env)['q1']['start']; t0 = time.time()
    for attempt in (1, 2):
        ok, e, a = at_start(node, env)
        if ok: return dict(ok=True, err_xy=e, err_yaw_deg=a, time_s=time.time() - t0, attempts=attempt - 1)
        if e > 0.04:
            r = navigate(node, s, bt_path('REPOSITION'), 90, goal_yaw=s[2])
            node.stop(); node.spin_for(1.0)
        t1 = time.time()
        while time.time() - t1 < 25 and node.amcl and external_clearance(node) > 0.27:                   # in-place yaw alignment, P-controller capped at 0.3 rad/s
            err = wrap(s[2] - node.amcl[2])
            if abs(math.degrees(err)) < 3.0: break
            v = Twist(); v.angular.z = float(np.clip(1.0 * err, -0.3, 0.3)); v.angular.z = math.copysign(max(abs(v.angular.z), 0.08), v.angular.z)
            node.vel_pub.publish(v); node.spin_for(0.1)
        node.stop(); node.spin_for(1.5)
        ok, e, a = at_start(node, env)
        if ok: return dict(ok=True, err_xy=e, err_yaw_deg=a, time_s=time.time() - t0, attempts=attempt)
        log(f'  reposition attempt {attempt}: {100*e:.1f} cm / {a:.1f} deg off S1 - clearing costmaps'); node.clear_costmaps(); node.spin_for(2.0)
    return dict(ok=False, err_xy=e, err_yaw_deg=a, time_s=time.time() - t0, attempts=2)

# ---------- route class from the executed path ----------
def route_class(env, xy):
    xy = np.asarray(xy)
    if len(xy) < 2: return 'unknown'
    if env == 'B':       # above or below the U (x in 1.1-2.3): top arm ~y 1.95, bottom arm ~y 0.45
        m = (xy[:, 0] > 1.1) & (xy[:, 0] < 2.3)
        if m.any(): return 'above_U' if xy[m, 1].max() > 2.0 else ('below_U' if xy[m, 1].min() < 0.35 else 'through')
    else:                # Env A: L-block bbox x 1.27-2.52, y 0.98-1.93
        m = (xy[:, 0] > 1.27) & (xy[:, 0] < 2.52)
        if m.any(): return 'above_L' if xy[m, 1].min() > 1.93 else ('below_L' if xy[m, 1].max() < 0.98 else 'between')
    return 'around_right_gap'
