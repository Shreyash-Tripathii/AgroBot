"""Everything that touches ROS / Gazebo: process control, the two world backends and the measuring node."""
import fcntl
import json
import math
import os
import select
import signal
import subprocess
import sys
import time

import numpy as np

from lib import geom

LAUNCH = os.path.join(geom.PKG, 'launch', 'bench.launch.py')
NAV_PROCS = ['lib/nav2_controller/controller_server', 'lib/nav2_planner/planner_server', 'lib/nav2_smoother/smoother_server',
             'lib/nav2_behaviors/behavior_server', 'lib/nav2_bt_navigator/bt_navigator', 'lib/nav2_velocity_smoother/velocity_smoother',
             'lib/nav2_amcl/amcl', 'lib/agrobot_emra_localization/emra_localizer', 'lib/nav2_map_server/map_server',
             'lib/nav2_lifecycle_manager/lifecycle_manager', 'lib/tf2_ros/static_transform_publisher']
SIM_PROCS = ['gz sim', 'lib/ros_gz_bridge/parameter_bridge', 'lib/ros_gz_image/image_bridge', 'lib/laser_filters/scan_to_scan_filter_chain',
             'lib/robot_localization/ekf_node', 'lib/robot_state_publisher/robot_state_publisher', 'scripts/lib/fake_world.py',
             'scripts/lib/gz_pose_helper.py']
CPU_NAV = NAV_PROCS[:9]


SET_POSE_TRIES = 4
STACK_TRIES = 3
BRINGUP_FAILED = b'Failed to bring up all requested nodes'

LOCK = os.environ.get('EMRA_NAV_LOCK', '/tmp/emra_nav_harness.lock')
REAL_DOMAIN, FAKE_DOMAIN = '79', '81'
_lock = None


def acquire_lock(path=LOCK):
    """Only one harness at a time on this computer: two would share CPU, spoil each other's timings and, in one DDS
    domain, mix two simulators (/clock and /tf of both -> TF_OLD_DATA floods). Held until the process exits."""
    global _lock
    if _lock is not None:
        return _lock
    f = open(path, 'a+')
    try:
        fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        f.seek(0)
        raise SystemExit(f'another experiment harness is running ({f.read().strip() or "unknown"}); wait for it or stop it first')
    f.seek(0)
    f.truncate()
    f.write(f'pid {os.getpid()}: {" ".join(sys.argv)}\n')
    f.flush()
    _lock = f
    return f


def ros_env(backend='gz'):
    """A private, localhost-only DDS domain: the experiments never touch the robot network. The stand-in (fake) backend
    has its own domain, so a test can never publish into a Gazebo session."""
    acquire_lock()
    os.environ['ROS_DOMAIN_ID'] = os.environ.get('EMRA_DOMAIN', FAKE_DOMAIN if backend == 'fake' else REAL_DOMAIN)
    if backend == 'fake':
        os.environ['ROS_DOMAIN_ID'] = os.environ.get('EMRA_FAKE_DOMAIN', FAKE_DOMAIN)
    os.environ['RMW_IMPLEMENTATION'] = 'rmw_cyclonedds_cpp'
    os.environ.pop('CYCLONEDDS_URI', None)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ.setdefault('GZ_PARTITION', 'emra_nav')
    if 'AMENT_PREFIX_PATH' not in os.environ:
        raise SystemExit('source /opt/ros/jazzy/setup.bash and ~/ros2_ws/install/setup.bash first (or use run.sh)')


def init_rclpy():
    """rclpy without its signal handler, which would tear the context down under a running trial (an interrupt was then
    recorded as a harness error and ended in a traceback). Ctrl-C and kill both raise KeyboardInterrupt instead."""
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, signal.default_int_handler)


def domain_of(pid):
    try:
        env = open(f'/proc/{pid}/environ', 'rb').read().split(b'\0')
    except OSError:
        return None
    return next((e.split(b'=', 1)[1].decode() for e in env if e.startswith(b'ROS_DOMAIN_ID=')), '0')


def pids(pattern):
    out = []
    me = os.getpid()
    for d in os.listdir('/proc'):
        if not d.isdigit() or int(d) == me:
            continue
        try:
            argv = open(f'/proc/{d}/cmdline', 'rb').read().split(b'\0')
        except OSError:
            continue
        cmd = b' '.join(argv).decode(errors='ignore')
        if pattern in cmd and not os.path.basename(argv[0].decode(errors='ignore')) in ('bash', 'sh', 'grep', 'pgrep'):
            out.append(int(d))
    return out


def kill_leftovers(patterns):
    """Kill stale processes of THIS experiment domain only (never another ROS session, e.g. a stack you started by hand)."""
    mine = os.environ.get('ROS_DOMAIN_ID', REAL_DOMAIN)
    for p in patterns:
        for pid in pids(p):
            if domain_of(pid) != mine:
                continue
            try:
                os.kill(pid, signal.SIGKILL)
            except OSError:
                pass


def cpu_seconds(patterns):
    """utime+stime of all matching processes, summed (s)."""
    tick = os.sysconf('SC_CLK_TCK')
    total = 0.0
    for p in patterns:
        for pid in pids(p):
            try:
                f = open(f'/proc/{pid}/stat').read().rsplit(')', 1)[1].split()
                total += (int(f[11]) + int(f[12])) / tick
            except (OSError, IndexError):
                pass
    return total


class Proc:
    def __init__(self, cmd, log):
        self.log = open(log, 'ab')
        self.p = subprocess.Popen(cmd, stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)

    def alive(self):
        return self.p.poll() is None

    def stop(self, grace=6.0):
        for sig, wait in ((signal.SIGINT, grace), (signal.SIGKILL, 3.0)):
            if self.p.poll() is None:
                try:
                    os.killpg(os.getpgid(self.p.pid), sig)
                except ProcessLookupError:
                    break
                try:
                    self.p.wait(timeout=wait)
                except subprocess.TimeoutExpired:
                    pass
        self.log.close()


class Stack:
    """The Nav2 processes of one run."""

    def __init__(self, probe, rundir, params, map_yaml='', loc='amcl', nav=False, bt='', static_pose=''):
        cmd = ['ros2', 'launch', LAUNCH, f'params:={params}', f'map:={map_yaml}', f'loc:={loc}', f'nav:={"true" if nav else "false"}']
        if bt:
            cmd.append(f'bt:={bt}')
        if static_pose:
            cmd.append(f'static_pose:={static_pose}')
        self.probe, self.loc, self.nav, self.static = probe, loc, nav, static_pose
        self.t_launch_wall = time.time()
        self.log = os.path.join(rundir, 'nav.log')
        self.log_from = os.path.getsize(self.log) if os.path.isfile(self.log) else 0
        self.proc = Proc(cmd, self.log)

    def check(self):
        """Raise as soon as this launch cannot come up any more (a Nav2 lifecycle manager now and then loses a service
        reply, gives up and leaves the nodes inactive for good)."""
        if not self.proc.alive():
            raise RuntimeError('the Nav2 launch exited (see nav.log)')
        with open(self.log, 'rb') as f:
            f.seek(self.log_from)
            if BRINGUP_FAILED in f.read():
                raise RuntimeError('a Nav2 lifecycle manager gave up on the bring-up (see nav.log)')

    def wait_active(self, nodes, timeout=60.0):
        t0 = time.time()
        for n in nodes:
            while not self.probe.is_active(n):
                self.check()
                if time.time() - t0 > timeout:
                    raise TimeoutError(f'{n} did not become active within {timeout:.0f} s (see nav.log)')
                self.probe.spin(0.1)

    def stop(self):
        self.proc.stop()
        kill_leftovers(NAV_PROCS)


# ---------------------------------------------------------------- world backends
class FakeBackend:
    """Kinematic stand-in for Gazebo (scripts/lib/fake_world.py): same topics, used ONLY to test the harness."""
    name = 'fake'

    def __init__(self, probe, logdir):
        self.probe, self.logdir, self.proc = probe, logdir, None
        from geometry_msgs.msg import PoseStamped, Twist
        self.PoseStamped, self.Twist = PoseStamped, Twist
        self.pose_pub = probe.create_publisher(PoseStamped, '/fake/set_pose', 10)
        self.vel_pub = probe.create_publisher(Twist, '/fake/obstacle_vel', 10)
        probe.create_subscription(PoseStamped, '/fake/gt', self.on_gt, 50)
        self.obstacle = None

    def on_gt(self, m):
        yaw = 2 * math.atan2(m.pose.orientation.z, m.pose.orientation.w)
        yaw = (yaw + math.pi) % (2 * math.pi) - math.pi
        if m.header.frame_id == 'agrobot':
            self.probe.on_gt((m.pose.position.x, m.pose.position.y, yaw))
        else:
            self.obstacle = (m.pose.position.x, m.pose.position.y)

    def start(self, variant, pose):
        kill_leftovers(SIM_PROCS + NAV_PROCS)
        self.probe.assert_quiet()
        self.probe.new_world()
        self.proc = Proc(['python3', os.path.join(geom.PKG, 'scripts', 'lib', 'fake_world.py'), f'--variant={variant}',
                          '--pose=' + ','.join(map(str, pose))], os.path.join(self.logdir, f'sim_{variant}.log'))
        self.probe.wait_scan(60)

    def _send(self, name, x, y, yaw):
        m = self.PoseStamped()
        m.header.frame_id = name
        m.pose.position.x, m.pose.position.y = float(x), float(y)
        m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.pose_pub.publish(m)

    def teleport(self, pose):
        for _ in range(3):
            self._send('agrobot', *pose)
            self.probe.spin(0.05)

    def place_obstacle(self, xy):
        self.move_obstacle((0.0, 0.0))
        for _ in range(3):
            self._send('obstacle', xy[0], xy[1], 0.0)
            self.probe.spin(0.05)

    def move_obstacle(self, vel):
        m = self.Twist()
        m.linear.x, m.linear.y = float(vel[0]), float(vel[1])
        self.vel_pub.publish(m)

    def obstacle_xy(self):
        return self.obstacle

    def stop(self):
        if self.proc:
            self.proc.stop()
            self.proc = None
        kill_leftovers(SIM_PROCS)


class GzBackend:
    """One headless Gazebo per world. Poses come from, and teleports go through, gz transport (entities have names there);
    teleports are requested by gz_pose_helper.py."""
    name = 'gz'

    def __init__(self, probe, logdir):
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.msgs10.twist_pb2 import Twist
        from gz.transport13 import Node
        self.Pose_V, self.GzTwist = Pose_V, Twist
        self.GzNode = Node
        self.probe, self.logdir, self.proc, self.node, self.world = probe, logdir, None, None, None
        self.obstacle = None
        self.helper = None

    def world_file(self, variant):
        from lib import worlds
        return worlds.ensure(variant)

    def start(self, variant, pose):
        kill_leftovers(SIM_PROCS + NAV_PROCS)
        self.probe.assert_quiet()
        self.probe.new_world()
        sdf, self.world = self.world_file(variant)
        self.proc = Proc(['ros2', 'launch', 'agrobot_gazebo', 'sim.launch.py', 'gui:=false', 'moveit:=false', f'world:={sdf}',
                          f'x:={pose[0]}', f'y:={pose[1]}', f'yaw:={pose[2]}'], os.path.join(self.logdir, f'sim_{variant}.log'))
        self.connect(self.world)
        self.probe.wait_scan(90)
        t0 = time.time()
        while self.probe.gt is None:
            if time.time() - t0 > 30:
                raise TimeoutError('no ground-truth pose of model "agrobot" from gz transport')
            self.probe.spin(0.1)
        self.probe.spin(5.0)                                   # controllers and EKF settle

    def connect(self, world):
        self.world = world
        self.node = self.GzNode()
        self.node.subscribe(self.Pose_V, f'/world/{world}/dynamic_pose/info', self.on_poses)
        self.vel = self.node.advertise('/model/obstacle/cmd_vel', self.GzTwist)

    def on_poses(self, msg):
        for p in msg.pose:
            if p.name == 'agrobot':
                q = p.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                self.probe.on_gt((p.position.x, p.position.y, yaw))
            elif p.name == 'obstacle':
                self.obstacle = (p.position.x, p.position.y)

    def helper_cmd(self):
        return ['python3', '-u', os.path.join(geom.PKG, 'scripts', 'lib', 'gz_pose_helper.py')]

    def stop_helper(self):
        if self.helper:
            self.helper.kill()
            self.helper.wait()
            self.helper = None

    def ask_helper(self, request, timeout):
        """-> 'ok' / 'fail', or '' when the helper does not answer (it is then replaced at the next request)."""
        if self.helper is None or self.helper.poll() is not None:
            self.helper = subprocess.Popen(self.helper_cmd(), stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
        try:
            self.helper.stdin.write(json.dumps(request) + '\n')
            self.helper.stdin.flush()
            if select.select([self.helper.stdout], [], [], timeout)[0]:
                answer = self.helper.stdout.readline().strip()
                if answer:
                    return answer
        except OSError:
            pass
        self.stop_helper()
        return ''

    def set_pose(self, name, x, y, z, yaw):
        """Setting a pose twice does no harm, so a request that fails is simply made again."""
        req = {'world': self.world, 'name': name, 'x': float(x), 'y': float(y), 'z': float(z), 'yaw': float(yaw)}
        for attempt in range(1, SET_POSE_TRIES + 1):
            answer = self.ask_helper(req, 5.0)
            if answer == 'ok':
                return
            print(f'  gz set_pose of {name}: attempt {attempt}/{SET_POSE_TRIES} failed ({answer or "no answer"})', flush=True)
            self.probe.spin(0.2)
        raise RuntimeError(f'gz set_pose of {name} failed {SET_POSE_TRIES} times')

    def teleport(self, pose):
        self.set_pose('agrobot', pose[0], pose[1], 0.05, pose[2])
        self.probe.spin(0.3)

    def place_obstacle(self, xy):
        self.move_obstacle((0.0, 0.0))
        self.set_pose('obstacle', xy[0], xy[1], 0.35, 0.0)
        self.probe.spin(0.2)

    def move_obstacle(self, vel):
        m = self.GzTwist()
        m.linear.x, m.linear.y = float(vel[0]), float(vel[1])
        self.vel.publish(m)

    def obstacle_xy(self):
        return self.obstacle

    def stop(self):
        self.stop_helper()
        if self.proc:
            self.proc.stop(10.0)
            self.proc = None
        kill_leftovers(SIM_PROCS)
        self.node = None


# ---------------------------------------------------------------- measuring node
def make_probe():
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
    from lifecycle_msgs.srv import GetState
    from nav_msgs.msg import Path
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Float64MultiArray, String
    from std_srvs.srv import Empty
    from tf2_ros import Buffer, TransformListener

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)

    class Probe(Node):
        def __init__(self):
            super().__init__('emra_nav_probe', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
            self.gt = None
            self.scan = None
            self.noise = 0.0
            self.rng = np.random.default_rng(1)
            self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
            self.noisy_pub = self.create_publisher(LaserScan, '/scan_noisy', qos_profile_sensor_data)
            self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, latched)
            self.create_subscription(String, '/emra_localizer/state', self.on_state, latched)
            self.create_subscription(String, '/emra_localizer/status', self.on_status, 10)
            self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 20)
            self.create_subscription(Float64MultiArray, '/bench/controller_cycle', self.on_cycle, 200)
            self.create_subscription(Path, '/plan', self.on_plan, 10)
            self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
            self.tfb = Buffer()
            self.tfl = TransformListener(self.tfb, self)
            self._cl = {}
            self._GetState, self._Empty, self._Twist = GetState, Empty, Twist
            self.ActionClient = ActionClient
            self.reset_records()

        def reset_records(self):
            self.amcl, self.states, self.status, self.cmd, self.cycles, self.plans = [], [], [], [], [], []
            self.v, self.w = 0.0, 0.0

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def spin(self, s):
            end = time.time() + s
            while True:
                rclpy.spin_once(self, timeout_sec=0.01)
                if time.time() >= end:
                    break

        def sim_sleep(self, s):
            t0, w0 = self.now(), time.time()
            while self.now() - t0 < s and time.time() - w0 < 3 * s + 10:
                rclpy.spin_once(self, timeout_sec=0.01)

        # callbacks
        def on_gt(self, pose):
            self.gt = pose

        def on_scan(self, m):
            self.scan = m
            if self.noise > 0:
                r = np.array(m.ranges, dtype=np.float32)
                ok = np.isfinite(r)
                r[ok] += self.rng.normal(0.0, self.noise, int(ok.sum())).astype(np.float32)
                out = LaserScan()
                for f in ('header', 'angle_min', 'angle_max', 'angle_increment', 'time_increment', 'scan_time', 'range_min', 'range_max'):
                    setattr(out, f, getattr(m, f))
                out.ranges = r.tolist()
                self.noisy_pub.publish(out)

        def on_amcl(self, m):
            c = m.pose.covariance
            p = m.pose.pose
            self.amcl.append((self.now(), p.position.x, p.position.y, 2 * math.atan2(p.orientation.z, p.orientation.w), c[0], c[7], c[35]))

        def on_state(self, m):
            self.states.append((self.now(), m.data))

        def on_status(self, m):
            try:
                self.status.append((self.now(), json.loads(m.data)))
            except ValueError:
                pass

        def on_cmd(self, m):
            self.v, self.w = m.linear.x, m.angular.z
            self.cmd.append((self.now(), self.v, self.w))

        def on_cycle(self, m):
            self.cycles.append((self.now(), *m.data))

        def on_plan(self, m):
            self.plans.append((self.now(), [(p.pose.position.x, p.pose.position.y) for p in m.poses]))

        # queries
        def estimate(self, max_age=1.0):
            """map -> base_footprint (x, y, yaw) as the newest map->odom composed with the newest odom->base_footprint
            (localizers post-date map->odom by transform_tolerance, so a single lookup would lag by that much).
            NaNs when the localizer has not published a transform."""
            try:
                m = self.tfb.lookup_transform('map', 'odom', rclpy.time.Time())
                o = self.tfb.lookup_transform('odom', 'base_footprint', rclpy.time.Time())
            except Exception:
                return (float('nan'),) * 3
            stamp = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
            if stamp and self.now() - stamp > max_age:
                return (float('nan'),) * 3
            def yaw(q):
                return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            a, t, u = yaw(m.transform.rotation), m.transform.translation, o.transform.translation
            th = a + yaw(o.transform.rotation)
            return (t.x + math.cos(a) * u.x - math.sin(a) * u.y, t.y + math.sin(a) * u.x + math.cos(a) * u.y,
                    math.atan2(math.sin(th), math.cos(th)))

        def clear_tf(self):
            self.tfb.clear()

        def new_world(self):
            """Forget everything of the previous simulator. A new one starts its clock at zero again: transforms kept from
            the old one would be newer than all new ones, which TF then rejects with a TF_OLD_DATA warning each."""
            self.clear_tf()
            self.scan = self.gt = None

        def assert_quiet(self, timeout=25.0):
            """Before a simulator is started nobody else may publish /clock or /scan in our domain. (A simulator that was
            just killed stays visible until its DDS lease runs out, hence the wait.)"""
            t0 = time.time()
            self.spin(1.0)
            while True:
                n = {t: self.count_publishers(t) for t in ('/clock', '/scan')}
                if not any(n.values()):
                    return
                if time.time() - t0 > timeout:
                    raise RuntimeError(f'other publishers in ROS domain {os.environ.get("ROS_DOMAIN_ID")}: {n} - '
                                       'stop the other simulation first')
                self.spin(0.5)

        def wait_scan(self, timeout):
            self.scan = None
            t0 = time.time()
            while self.scan is None:
                if time.time() - t0 > timeout:
                    raise TimeoutError(f'no /scan within {timeout:.0f} s')
                self.spin(0.1)

        def fresh_scan(self, after, timeout=10.0):
            t0 = time.time()
            while True:
                if self.scan is not None:
                    s = self.scan.header.stamp.sec + 1e-9 * self.scan.header.stamp.nanosec
                    if s > after:
                        return self.scan
                if time.time() - t0 > timeout:
                    raise TimeoutError('no fresh /scan')
                self.spin(0.02)

        def lidar_in_base(self):
            t0 = time.time()
            while time.time() - t0 < 10:
                try:
                    t = self.tfb.lookup_transform('base_footprint', self.scan.header.frame_id, rclpy.time.Time())
                    q = t.transform.rotation
                    return (t.transform.translation.x, t.transform.translation.y, math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z))
                except Exception:
                    self.spin(0.1)
            raise TimeoutError('no TF base_footprint -> lidar')

        def client(self, typ, name):
            if name not in self._cl:
                self._cl[name] = self.create_client(typ, name)
            return self._cl[name]

        def call(self, typ, name, req=None, timeout=3.0):
            c = self.client(typ, name)
            if not c.wait_for_service(timeout_sec=timeout):
                return None
            f = c.call_async(req if req is not None else typ.Request())
            t0 = time.time()
            while not f.done() and time.time() - t0 < timeout:
                rclpy.spin_once(self, timeout_sec=0.01)
            if not f.done():
                c.remove_pending_request(f)
                return None
            return f.result()

        def call_nowait(self, name):
            c = self.client(Empty, name)
            if c.service_is_ready():
                c.call_async(Empty.Request())

        def is_active(self, node):
            r = self.call(GetState, f'/{node}/get_state', timeout=1.0)
            return r is not None and r.current_state.label == 'active'

        def drive(self, v, w):
            m = Twist()
            m.linear.x, m.angular.z = float(v), float(w)
            self.cmd_pub.publish(m)

    return Probe()
