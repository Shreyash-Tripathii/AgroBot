#!/usr/bin/env python3
"""
autonomy_manager: start, switch and shut down agrobot_navigation's autonomy launch from a service call
(Foxglove buttons), and report what is going on inside it.

  /autonomy_manager/start_explore | start_mapping | start_localization | stop   std_srvs/Trigger
        a start_* while another mode runs first shuts that one down (mapping saves its map on the way)
  /autonomy_manager/state    std_msgs/String   stopped | starting | running | stopping | crashed
  /autonomy_manager/mode     std_msgs/String   explore | mapping | localization | none
  /autonomy_manager/log      rcl_interfaces/Log  everything the launch prints (transient_local, 300 lines)
  /diagnostics               hardware_id "nav_launch"     "Autonomy launch" + one entry per ROS node it started
                             hardware_id "nav_lifecycle"  lifecycle state of every lifecycle node in it
                             hardware_id "nav_plugins"    which plugin is loaded in each part of the Nav2 stack
                                                          (planner, smoother, controller, checkers, behaviors,
                                                          costmap layers, behaviour tree, localization)

Parameters: sim (bool, passes sim:=true), map_name (used by mapping to save / localization to load),
stack:  "default" (default) -> autonomy.launch.py       with controller:=dwb  (DWB controller + AMCL localization)
        "emra"              -> autonomy_emra.launch.py  with controller:=emra (EMRA controller + EMRA localizer)
extra_args (extra launch arguments appended last, normally empty), stop_timeout (s, graceful shutdown before
SIGTERM / SIGKILL). stack / extra_args apply the next time a mode button is pressed, e.g.
  ros2 param set /autonomy_manager stack emra        ros2 param set /autonomy_manager stack default
"""
import os
import re
import shlex
import signal
import subprocess
import threading
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from lifecycle_msgs.srv import GetState
from rcl_interfaces.srv import GetParameters
from rcl_interfaces.msg import Log
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

ANSI = re.compile(r'\x1b\[[0-9;]*[A-Za-z]')
PROC_TAG = re.compile(r'^\[([\w.\-]+?)(?:-\d+)?\]\s*')       # "[controller_server-3] ..." -> controller_server
LEVEL_TAG = re.compile(r'^\[(DEBUG|INFO|WARN|ERROR|FATAL)\]\s*(?:\[[\d.]+\]\s*)?(?:\[[^\]]+\]:\s*)?')
IGNORE_NODES = re.compile(r'(^/?_)|ros2cli|launch_ros|transform_listener_impl|rviz|foxglove|autonomy_manager|arm_commander|'
                          r'lidar_manager|telemetry_monitor|daemon')
MODES = ('explore', 'mapping', 'localization')
STATE_LEVEL = {'active': DiagnosticStatus.OK, 'inactive': DiagnosticStatus.WARN,
               'unconfigured': DiagnosticStatus.WARN, 'finalized': DiagnosticStatus.ERROR}


def log_level(line):
    u = line.upper()
    if '[FATAL' in u or 'TRACEBACK' in u or 'TERMINATE CALLED' in u:
        return Log.FATAL
    if '[ERROR' in u:
        return Log.ERROR
    if '[WARN' in u:
        return Log.WARN
    if '[DEBUG' in u:
        return Log.DEBUG
    return Log.INFO


class AutonomyManager(Node):
    def __init__(self):
        super().__init__('autonomy_manager')
        d = self.declare_parameter
        self.sim = bool(d('sim', False).value)
        self.stop_timeout = float(d('stop_timeout', 30.0).value)
        d('map_name', '')
        d('extra_args', '')
        d('stack', 'default')

        cb = ReentrantCallbackGroup()
        self.cb = cb
        self.log_pub = self.create_publisher(Log, '/autonomy_manager/log', QoSProfile(
            depth=300, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, '/autonomy_manager/state', latched)
        self.mode_pub = self.create_publisher(String, '/autonomy_manager/mode', latched)
        self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        for m in MODES:
            self.create_service(Trigger, f'/autonomy_manager/start_{m}',
                                lambda req, res, m=m: self._svc_start(m, res), callback_group=cb)
        self.create_service(Trigger, '/autonomy_manager/stop', self._svc_stop, callback_group=cb)
        self.create_timer(1.0, self._tick, callback_group=cb)

        self.lock = threading.RLock()      # state shared with the reader thread and the timers
        self.op_lock = threading.RLock()   # one start / stop at a time (start() stops the old launch first)
        self.state, self.detail, self.mode = 'stopped', '', 'none'
        self.proc = None
        self.thread = None
        self.stop_requested = False
        self.started_at = None
        self.baseline = set()
        self.seen = {}                 # fqn -> last time it was present
        self.lc_clients = {}              # fqn -> GetState client
        self.pending = {}              # fqn -> (future, t_sent)
        self.lifecycle = {}            # fqn -> (label, t)
        self.last_error = ''
        self.last_exit = None
        self.param_clients = {}        # node -> GetParameters client
        self.plugins = []              # cached DiagnosticStatus list (hardware_id nav_plugins)
        self.plugins_t = 0.0
        self.alive = True
        self._publish_state()
        threading.Thread(target=self._plugin_worker, daemon=True).start()

    # ------------------------------------------------------------------ small helpers
    def _emit(self, name, text, level=None):
        for line in text.splitlines() or ['']:
            m = Log()
            m.stamp = self.get_clock().now().to_msg()
            m.level = level if level is not None else log_level(line)
            m.name, m.msg = name, line
            m.file, m.function, m.line = '', '', 0
            self.log_pub.publish(m)
            if name != 'autonomy_manager':
                print(f'[{name}] {line}', flush=True)

    def _note(self, text, level=Log.INFO):
        (self.get_logger().warning if level >= Log.WARN else self.get_logger().info)(text)
        self._emit('autonomy_manager', text, level)

    def _set(self, state, detail='', mode=None):
        with self.lock:
            self.state, self.detail = state, detail
            if mode is not None:
                self.mode = mode
        self._publish_state()

    def _publish_state(self):
        self.state_pub.publish(String(data=self.state))
        self.mode_pub.publish(String(data=self.mode))

    def _nodes_now(self):
        out = set()
        for name, ns in self.get_node_names_and_namespaces():
            fqn = (ns.rstrip('/') + '/' + name)
            if not IGNORE_NODES.search(fqn):
                out.add(fqn)
        return out

    # ------------------------------------------------------------------ process control
    def start(self, mode):
        with self.op_lock:
            return self._start(mode)

    def _start(self, mode):
        if self.state in ('starting', 'running', 'stopping'):
            self._note(f'switching {self.mode} -> {mode}: shutting the current launch down first')
            self.stop()
        with self.lock:
            self.stop_requested = False
            self.baseline = self._nodes_now()
            self.seen.clear()
            self.lifecycle.clear()
            self.lc_clients.clear()
            self.pending.clear()
            self.last_error, self.last_exit = '', None
            stack = (self.get_parameter('stack').value or 'default').strip().lower()
            if stack not in ('emra', 'default'):
                self._note(f'unknown stack "{stack}" (use emra or default) - using default')
                stack = 'default'
            launch_file, controller = (('autonomy_emra.launch.py', 'emra') if stack == 'emra'
                                       else ('autonomy.launch.py', 'dwb'))
            args = ['ros2', 'launch', 'agrobot_navigation', launch_file,
                    f'mode:={"mapping" if mode == "explore" else mode}',
                    f'explore:={"true" if mode == "explore" else "false"}',
                    f'controller:={controller}']
            if self.sim:
                args.append('sim:=true')
            map_name = self.get_parameter('map_name').value
            if map_name:
                args.append(f'map_name:={map_name}')
            try:
                args += shlex.split(self.get_parameter('extra_args').value or '')
            except ValueError as e:
                self._note(f'bad extra_args: {e}', Log.ERROR)
                return False, f'bad extra_args: {e}'
            self._note('starting: ' + ' '.join(args))
            try:
                self.proc = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                             bufsize=1, start_new_session=True, errors='replace')
            except OSError as e:
                self._set('crashed', f'cannot start: {e}', mode)
                return False, f'cannot start: {e}'
            self.started_at = time.monotonic()
            self._set('starting', '', mode)
            self.thread = threading.Thread(target=self._reader, args=(self.proc, mode), daemon=True)
            self.thread.start()
        return True, f'starting {mode}'

    def _reader(self, proc, mode):
        for raw in proc.stdout:
            line = ANSI.sub('', raw.rstrip())
            if not line:
                continue
            level = log_level(line)
            tag = PROC_TAG.match(line)
            name = tag.group(1) if tag else 'autonomy'
            body = LEVEL_TAG.sub('', PROC_TAG.sub('', line, 1)) or line
            self._emit(name, body, level)
            if level >= Log.ERROR:
                self.last_error = f'{name}: {body}'[:200]
        rc = proc.wait()
        self.last_exit = rc
        if self.stop_requested:
            self._note(f'autonomy launch stopped (exit code {rc})')
            self._set('stopped', '', 'none')
        elif rc == 0:
            self._note('autonomy launch finished (exit code 0)')
            self._set('stopped', 'finished', 'none')
        else:
            self._note(f'autonomy launch died with exit code {rc}', Log.ERROR)
            self._set('crashed', f'exit code {rc}')
        self._mark_stopped()

    def _mark_stopped(self):
        """One last 'stopped' (STALE) status for every node so the Foxglove panels do not show old data."""
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        with self.lock:
            for fqn in sorted(self.seen):
                for hw in ('nav_launch', 'nav_lifecycle'):
                    if hw == 'nav_lifecycle' and fqn not in self.lc_clients:
                        continue
                    arr.status.append(DiagnosticStatus(level=DiagnosticStatus.STALE, name=fqn, hardware_id=hw,
                                                       message='stopped'))
            self.seen.clear()
            self.lc_clients.clear()
            self.lifecycle.clear()
            self.pending.clear()
        if arr.status:
            self.diag_pub.publish(arr)

    def stop(self):
        with self.op_lock:
            return self._stop()

    def _stop(self):
        with self.lock:
            p, t = self.proc, self.thread
            if not p or p.poll() is not None:
                if self.state != 'stopped':
                    self._set('stopped', '', 'none')
                return True, 'was not running'
            self.stop_requested = True
            self._set('stopping', '')
        self._note('shutting the autonomy launch down (Ctrl-C) ...')
        for sig, wait in ((signal.SIGINT, self.stop_timeout), (signal.SIGTERM, 8.0), (signal.SIGKILL, 5.0)):
            try:
                os.killpg(os.getpgid(p.pid), sig)
            except (ProcessLookupError, PermissionError):
                break
            end = time.monotonic() + wait
            while time.monotonic() < end and p.poll() is None:
                time.sleep(0.2)
            if p.poll() is not None:
                break
            self._note(f'still alive after {wait:.0f} s, escalating', Log.WARN)
        if t:
            t.join(5.0)
        return True, 'stopped'

    # ------------------------------------------------------------------ monitoring
    def _tick(self):
        with self.lock:
            self._tick_locked()

    def _tick_locked(self):
        now = time.monotonic()
        running = self.state in ('starting', 'running', 'stopping')
        if running:
            present = self._nodes_now() - self.baseline
            for fqn in present:
                self.seen[fqn] = now
            if self.state == 'starting' and self.proc and self.proc.poll() is None and \
                    now - self.started_at > 6.0 and self.seen:
                self._set('running', '')
            self._poll_lifecycle(present)
        self._publish_diag(now)
        self._publish_state()

    def _poll_lifecycle(self, present):
        services = dict(self.get_service_names_and_types())
        for fqn in list(present):
            srv = f'{fqn}/get_state'
            if srv not in services or 'lifecycle_msgs/srv/GetState' not in services[srv]:
                continue
            if fqn not in self.lc_clients:
                self.lc_clients[fqn] = self.create_client(GetState, srv, callback_group=self.cb)
            fut = self.pending.get(fqn)
            if fut and fut[0].done():
                try:
                    self.lifecycle[fqn] = (fut[0].result().current_state.label, time.monotonic())
                except Exception:
                    pass
                del self.pending[fqn]
            elif fut and time.monotonic() - fut[1] > 5.0:
                del self.pending[fqn]
            if fqn not in self.pending and self.lc_clients[fqn].service_is_ready():
                self.pending[fqn] = (self.lc_clients[fqn].call_async(GetState.Request()), time.monotonic())

    # ------------------------------------------------------------------ loaded Nav2 plugins
    PLUGIN_SOURCES = [   # (row name, node, parameter listing the plugin names)
        ('Global planner', '/planner_server', 'planner_plugins'),
        ('Path smoother', '/smoother_server', 'smoother_plugins'),
        ('Local controller', '/controller_server', 'controller_plugins'),
        ('Goal checker', '/controller_server', 'goal_checker_plugins'),
        ('Progress checker', '/controller_server', 'progress_checker_plugins'),
        ('Behaviors (recoveries)', '/behavior_server', 'behavior_plugins'),
        ('Local costmap layers', '/local_costmap/local_costmap', 'plugins'),
        ('Global costmap layers', '/global_costmap/global_costmap', 'plugins'),
    ]

    @staticmethod
    def _pval(v):
        """rcl_interfaces/ParameterValue -> python (strings / string arrays only)"""
        if v.type == 4:
            return v.string_value
        if v.type == 9:
            return list(v.string_array_value)
        return None

    def _get_params(self, node, names, timeout=3.0):
        cli = self.param_clients.get(node)
        if cli is None:
            cli = self.param_clients[node] = self.create_client(GetParameters, f'{node}/get_parameters',
                                                                 callback_group=self.cb)
        if not cli.service_is_ready():
            return None
        fut = cli.call_async(GetParameters.Request(names=names))
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < timeout:
            time.sleep(0.02)
        if not fut.done() or fut.result() is None:
            return None
        return [self._pval(v) for v in fut.result().values]

    def _query_plugins(self, present):
        rows = []
        for title, node, list_param in self.PLUGIN_SOURCES:
            st = DiagnosticStatus(name=title, hardware_id='nav_plugins')
            if node not in present:
                st.level, st.message = DiagnosticStatus.STALE, 'not running'
                rows.append(st)
                continue
            # one parameter per request: asking for an undeclared one fails the whole request
            lst = (self._get_params(node, [list_param]) or [None])[0]
            if not (isinstance(lst, list) and lst):
                single = (self._get_params(node, [list_param[:-1]]) or [None])[0]     # e.g. progress_checker_plugin
                lst = [single] if isinstance(single, str) and single else None
            if not lst:
                st.level, st.message = DiagnosticStatus.WARN, f'{node}: no "{list_param}" parameter'
                rows.append(st)
                continue
            types = [(self._get_params(node, [f'{n}.plugin']) or [None])[0] for n in lst]
            parts = []
            for n, t in zip(lst, types):
                parts.append(f'{n} = {t or "?"}')
                st.values.append(KeyValue(key=n, value=str(t or '?')))
            st.level, st.message = DiagnosticStatus.OK, ', '.join(parts)
            rows.append(st)
        # behaviour tree used by NavigateToPose
        st = DiagnosticStatus(name='Behavior tree (navigate_to_pose)', hardware_id='nav_plugins')
        bt = self._get_params('/bt_navigator', ['default_nav_to_pose_bt_xml']) if '/bt_navigator' in present else None
        if bt and bt[0]:
            st.level, st.message = DiagnosticStatus.OK, os.path.basename(bt[0])
            st.values.append(KeyValue(key='file', value=bt[0]))
        elif '/bt_navigator' in present:
            st.level, st.message = DiagnosticStatus.OK, 'Nav2 default (navigate_to_pose_w_replanning_and_recovery.xml)'
        else:
            st.level, st.message = DiagnosticStatus.STALE, 'not running'
        rows.append(st)
        # localization / map->odom source
        st = DiagnosticStatus(name='Localization (map -> odom)', hardware_id='nav_plugins', level=DiagnosticStatus.OK)
        if '/emra_localizer' in present:
            st.message = 'EMRA localizer (emra_localizer)'
        elif '/amcl' in present:
            st.message = 'AMCL (nav2_amcl)' + (' + global_localizer spin' if '/global_localizer' in present else '')
        elif '/slam_toolbox' in present:
            st.message = 'SLAM Toolbox (mapping)'
        else:
            st.level, st.message = DiagnosticStatus.STALE, 'not running'
        rows.append(st)
        return rows

    def _plugin_worker(self):
        last_state = None
        while self.alive and rclpy.ok():
            time.sleep(1.0)
            if self.state not in ('running', 'starting'):
                if last_state != self.state:
                    self.plugins = [DiagnosticStatus(name='Nav2 stack', hardware_id='nav_plugins',
                                                     level=DiagnosticStatus.STALE, message='autonomy not running')]
                last_state = self.state
                continue
            # query right after start (every 3 s while starting) and every 10 s while running
            period = 3.0 if self.state == 'starting' or time.monotonic() - (self.started_at or 0) < 30 else 10.0
            if time.monotonic() - self.plugins_t < period:
                continue
            try:
                present = self._nodes_now()
                self.plugins = self._query_plugins(present)
            except Exception as e:      # never let the worker die
                self._note(f'plugin query failed: {e}', Log.WARN)
            self.plugins_t = time.monotonic()
            last_state = self.state

    def _publish_diag(self, now):
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        level = {'running': DiagnosticStatus.OK, 'stopped': DiagnosticStatus.OK,
                 'crashed': DiagnosticStatus.ERROR}.get(self.state, DiagnosticStatus.WARN)
        present = self._nodes_now() - self.baseline if self.state != 'stopped' else set()
        missing = sorted(set(self.seen) - present) if self.state in ('running', 'starting') else []
        if missing and self.state == 'running':
            level = max(level, DiagnosticStatus.WARN)
        text = self.state + (f': {self.detail}' if self.detail else '')
        if self.state != 'stopped':
            text = f'{self.mode} - {text}'
        st = DiagnosticStatus(level=level, name='Autonomy launch', hardware_id='nav_launch', message=text)
        up = now - self.started_at if self.started_at and self.state in ('starting', 'running') else 0
        for k, v in (('state', self.state), ('mode', self.mode), ('uptime_s', f'{up:.0f}'),
                     ('nodes started', len(self.seen)), ('nodes missing', ', '.join(missing)),
                     ('map_name', self.get_parameter('map_name').value or '(auto / latest)'),
                     ('last exit code', '' if self.last_exit is None else self.last_exit),
                     ('last error line', self.last_error)):
            st.values.append(KeyValue(key=k, value=str(v)))
        arr.status.append(st)
        for fqn in sorted(self.seen):
            here = fqn in present
            lc = self.lifecycle.get(fqn)
            if not here:
                lvl, msg = DiagnosticStatus.ERROR, 'missing (node disappeared)'
            elif lc:
                lvl, msg = STATE_LEVEL.get(lc[0], DiagnosticStatus.WARN), lc[0]
            else:
                lvl, msg = DiagnosticStatus.OK, 'alive'
            arr.status.append(DiagnosticStatus(level=lvl, name=fqn, hardware_id='nav_launch', message=msg))
            if fqn in self.lc_clients:
                label = lc[0] if lc else 'no answer yet'
                arr.status.append(DiagnosticStatus(
                    level=STATE_LEVEL.get(label, DiagnosticStatus.WARN) if here else DiagnosticStatus.ERROR,
                    name=fqn, hardware_id='nav_lifecycle', message=label if here else 'missing'))
        arr.status.extend(self.plugins)
        self.diag_pub.publish(arr)

    # ------------------------------------------------------------------ services
    def _svc_start(self, mode, res):
        res.success, res.message = self.start(mode)
        return res

    def _svc_stop(self, req, res):
        res.success, res.message = self.stop()
        return res

    def shutdown(self):
        self.alive = False
        try:
            self.stop()
        except Exception:
            if self.proc and self.proc.poll() is None:
                try:
                    os.killpg(os.getpgid(self.proc.pid), signal.SIGINT)
                except Exception:
                    pass


def main():
    rclpy.init()
    node = AutonomyManager()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    node.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
