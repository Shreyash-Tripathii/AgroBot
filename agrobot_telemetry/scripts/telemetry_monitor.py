#!/usr/bin/env python3
"""
AgroBot telemetry monitor: a tiny per-computer system monitor, plus (optionally) the health aggregator.
It subscribes to nothing high-rate: everything else is plotted straight from the source topics.

Runs once per RPi (and once on the PC / in the sim).  Publishes
  /telemetry/cpu_percent|mem_percent|cpu_temp_c   Float64, 1 Hz (the Foxglove System plot; no source topic exists)
  /diagnostics            "System (<hostname>)": CPU, memory, temperature, load, and the Raspberry Pi
                          throttle / under-voltage flags (yellow while throttled now, red if under-voltage
                          or throttling happened since boot); 1 Hz.
                          With controllers:=true also "Controllers" and "Hardware" (controller_manager,
                          one service call every 2 s).
With aggregate_health:=true (one instance, usually on the telemetry RPi) it also collects every
/diagnostics status of the whole robot and publishes, for viewers without a diagnostics panel (Rerun):
  /health/summary_md      std_msgs/String   markdown table of all statuses (republished every 2 s)
  /health/log             rcl_interfaces/Log  one line whenever a status changes level

Parameters: controllers (bool), aggregate_health (bool), republish_urdf (bool: repeat /robot_description every 5 s for Rerun), temp_warn_c (80), temp_error_c (90),
            inactive_ok (controllers that may be inactive), stale_s (age after which a status is "stale")
"""
import glob
import math
import os
import socket
import subprocess
import time

import rclpy
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rcl_interfaces.msg import Log
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64, String

OK, WARN, ERROR, STALE = 0, 1, 2, 3     # DiagnosticStatus levels (the message field itself is a one-byte bytes)
ICON = {OK: 'OK', WARN: 'WARN', ERROR: 'ERROR', STALE: 'stale'}
EMOJI = {OK: '🟢', WARN: '🟡', ERROR: '🔴', STALE: '⚪'}
LOG_LEVEL = {OK: Log.INFO, WARN: Log.WARN, ERROR: Log.ERROR, STALE: Log.WARN}
THROTTLE_FILE = '/sys/devices/platform/soc/soc:firmware/get_throttled'


def status(name, level, message, hardware_id, values=None):
    s = DiagnosticStatus()
    s.name, s.level, s.message, s.hardware_id = name, bytes([level]), message, hardware_id
    for k, v in (values or {}).items():
        s.values.append(KeyValue(key=str(k), value=str(v)))
    return s


class TelemetryMonitor(Node):
    def __init__(self):
        super().__init__('telemetry_monitor')
        d = self.declare_parameter
        self.controllers_on = bool(d('controllers', False).value)
        self.aggregate = bool(d('aggregate_health', False).value)
        self.republish_urdf = bool(d('republish_urdf', False).value)
        self.inactive_ok = set(d('inactive_ok', ['arm_position_controller']).value)
        # RPi 4/5 start throttling at 80 C; laptops run hotter, so override on a PC if you like
        self.temp_warn = float(d('temp_warn_c', 80.0).value)
        self.temp_error = float(d('temp_error_c', 90.0).value)
        self.stale_s = float(d('stale_s', 15.0).value)
        self.host = socket.gethostname()

        self.pub_diag = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        # CPU / memory / temperature have no source topic, so these three (1 Hz) feed the Foxglove System plot
        self.pub_cpu = self.create_publisher(Float64, '/telemetry/cpu_percent', 10)
        self.pub_mem = self.create_publisher(Float64, '/telemetry/mem_percent', 10)
        self.pub_temp = self.create_publisher(Float64, '/telemetry/cpu_temp_c', 10)
        self._cpu_prev = self._read_cpu()
        self.create_timer(1.0, self._slow)

        if self.controllers_on:
            self.cli_ctrl = self.create_client(ListControllers, '/controller_manager/list_controllers')
            self.cli_hw = self.create_client(ListHardwareComponents, '/controller_manager/list_hardware_components')
            self.controllers = self.hardware = None   # list of (name, state) or None = unreachable
            self._ctrl_future = self._hw_future = None
            self.create_timer(2.0, self._poll_services)

        if self.aggregate:
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
            self.pub_md = self.create_publisher(String, '/health/summary_md', latched)
            self.pub_log = self.create_publisher(Log, '/health/log', QoSProfile(
                depth=300, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
            self.entries = {}          # (hardware_id, name) -> [level, message, last_seen]
            self._last_md = ''
            self.create_subscription(DiagnosticArray, '/diagnostics', self._on_diag, 100)
            self.create_timer(2.0, self._publish_health)
        if self.republish_urdf:
            # robot_state_publisher publishes /robot_description ONCE (transient_local). Rewire / Rerun do not get that
            # latched message over Zenoh, so it is repeated every 5 s (tiny) as a volatile publisher on the same topic,
            # which Rewire turns into the 3D robot model (a volatile twin of the latched original).
            self._urdf = None
            self.create_subscription(String, '/robot_description', lambda m: setattr(self, '_urdf', m) if m.data else None, QoSProfile(
                depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
            self.pub_urdf = self.create_publisher(String, '/robot_description', 1)     # same topic name: Rewire derives the link frame names from the topic namespace
            self.create_timer(5.0, lambda: self._urdf is not None and self.pub_urdf.publish(self._urdf))
        self._throttle_cache = (0.0, 0)
        self.get_logger().info(f'System monitor on {self.host} (controllers={self.controllers_on}, '
                               f'aggregate_health={self.aggregate})')

    # ---- system metrics -----------------------------------------------------------------
    @staticmethod
    def _read_cpu():
        try:
            with open('/proc/stat') as f:
                v = [int(x) for x in f.readline().split()[1:]]
            return sum(v), v[3] + (v[4] if len(v) > 4 else 0)   # total, idle+iowait
        except OSError:
            return None

    def _cpu_percent(self):
        cur = self._read_cpu()
        if cur is None or self._cpu_prev is None:
            return float('nan')
        dt, di = cur[0] - self._cpu_prev[0], cur[1] - self._cpu_prev[1]
        self._cpu_prev = cur
        return 100.0 * (dt - di) / dt if dt > 0 else float('nan')

    @staticmethod
    def _mem_percent():
        try:
            info = {}
            with open('/proc/meminfo') as f:
                for line in f:
                    k, v = line.split(':')
                    info[k] = int(v.split()[0])
            return 100.0 * (1.0 - info['MemAvailable'] / info['MemTotal'])
        except (OSError, KeyError, ValueError):
            return float('nan')

    @staticmethod
    def _temp_c():
        best = float('nan')
        for p in glob.glob('/sys/class/thermal/thermal_zone*/temp'):
            try:
                with open(p) as f:
                    t = int(f.read().strip()) / 1000.0
                best = t if math.isnan(best) else max(best, t)
            except (OSError, ValueError):
                pass
        return best

    def _throttled(self):
        """Raspberry Pi firmware flags (0 on other machines); read at most every 5 s."""
        now = time.monotonic()
        if now - self._throttle_cache[0] < 5.0:
            return self._throttle_cache[1]
        val = 0
        try:
            with open(THROTTLE_FILE) as f:
                val = int(f.read().strip(), 0)
        except (OSError, ValueError):
            try:
                out = subprocess.run(['vcgencmd', 'get_throttled'], capture_output=True, text=True, timeout=1).stdout
                val = int(out.strip().split('=')[1], 0)
            except Exception:  # noqa: BLE001
                val = 0
        self._throttle_cache = (now, val)
        return val

    # ---- controller manager polling ----------------------------------------------------------
    def _poll_services(self):
        for cli, attr, req_t in ((self.cli_ctrl, '_ctrl_future', ListControllers.Request),
                                 (self.cli_hw, '_hw_future', ListHardwareComponents.Request)):
            old = getattr(self, attr)
            if old is not None and not old.done():
                continue
            if cli.service_is_ready():
                setattr(self, attr, cli.call_async(req_t()))
            else:
                setattr(self, attr, None)
                if cli is self.cli_ctrl:
                    self.controllers = None
                else:
                    self.hardware = None

    def _harvest(self):
        if self._ctrl_future is not None and self._ctrl_future.done():
            try:
                self.controllers = [(c.name, c.state) for c in self._ctrl_future.result().controller]
            except Exception:  # noqa: BLE001
                self.controllers = None
        if self._hw_future is not None and self._hw_future.done():
            try:
                self.hardware = [(c.name, c.state.label) for c in self._hw_future.result().component]
            except Exception:  # noqa: BLE001
                self.hardware = None

    # ---- 1 Hz diagnostics -------------------------------------------------------------------------
    def _slow(self):
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        cpu, mem, temp = self._cpu_percent(), self._mem_percent(), self._temp_c()
        thr = self._throttled()
        self.pub_cpu.publish(Float64(data=cpu))
        self.pub_mem.publish(Float64(data=mem))
        self.pub_temp.publish(Float64(data=temp))
        level, msg = OK, 'OK'
        if not math.isnan(temp) and temp >= self.temp_error:
            level, msg = ERROR, f'CPU temperature {temp:.0f} C'
        elif thr & 0x1:
            level, msg = ERROR, 'UNDER-VOLTAGE right now (check the power supply)'
        elif thr & 0x4:
            level, msg = ERROR, 'CPU THROTTLED right now'
        elif (not math.isnan(temp) and temp >= self.temp_warn) or cpu > 90 or mem > 90:
            level, msg = WARN, 'High load / temperature'
        elif thr & 0x50000:
            level, msg = WARN, 'under-voltage / throttling happened since boot'
        flags = [n for bit, n in ((0x1, 'under-voltage now'), (0x2, 'arm freq capped now'), (0x4, 'throttled now'),
                                  (0x8, 'soft temp limit now'), (0x10000, 'under-voltage since boot'),
                                  (0x20000, 'freq capped since boot'), (0x40000, 'throttled since boot'),
                                  (0x80000, 'soft temp limit since boot')) if thr & bit]
        load1 = os.getloadavg()[0] if hasattr(os, 'getloadavg') else float('nan')
        arr.status.append(status(f'System ({self.host})', level, msg, self.host, {
            'cpu %': f'{cpu:.1f}', 'memory %': f'{mem:.1f}', 'load 1m': f'{load1:.2f}',
            'cpu temp C': 'n/a' if math.isnan(temp) else f'{temp:.1f}',
            'pi throttle flags': hex(thr) if thr else 'none', 'flags': ', '.join(flags) or 'none'}))

        if self.controllers_on:
            self._harvest()
            if self.controllers is None:
                arr.status.append(status('Controllers', STALE, 'controller_manager not reachable', self.host))
            else:
                bad = [n for n, s in self.controllers
                       if s != 'active' and not (s == 'inactive' and n in self.inactive_ok)]
                arr.status.append(status(
                    'Controllers', ERROR if bad else OK,
                    f'not active: {", ".join(bad)}' if bad else f'{len(self.controllers)} loaded, all as expected',
                    self.host, dict(sorted(self.controllers))))
            if self.hardware is None:
                arr.status.append(status('Hardware', STALE, 'controller_manager not reachable', self.host))
            else:
                bad = [n for n, s in self.hardware if s != 'active']
                arr.status.append(status('Hardware', ERROR if bad else OK,
                                         f'not active: {", ".join(bad)}' if bad else 'all components active',
                                         self.host, dict(sorted(self.hardware))))
        self.pub_diag.publish(arr)

    # ---- health aggregation (Rerun has no diagnostics panel) -----------------------------------
    def _on_diag(self, msg):
        now = time.monotonic()
        for s in msg.status:
            key = (s.hardware_id or '-', s.name)
            old = self.entries.get(key)
            level = s.level if isinstance(s.level, int) else s.level[0]
            if old is None or old[0] != level:
                self._log(key, level, s.message, old[0] if old else None)
            self.entries[key] = [level, s.message, now]

    def _log(self, key, level, message, previous):
        m = Log()
        m.stamp = self.get_clock().now().to_msg()
        m.level = LOG_LEVEL.get(level, Log.INFO)
        m.name = 'health'
        was = '' if previous is None else f' (was {ICON.get(previous, previous)})'
        m.msg = f'[{key[0]}] {key[1]}: {ICON.get(level, level)}{was} - {message}'
        m.file, m.function, m.line = '', '', 0
        self.pub_log.publish(m)

    def _publish_health(self):
        now = time.monotonic()
        rows = []
        for (hw, name), (level, message, seen) in sorted(self.entries.items()):
            if now - seen > self.stale_s and level != STALE:
                level = STALE
            rows.append((hw, name, level, message))
        worst = max((r[2] for r in rows if r[2] != STALE), default=OK)
        # plain text, one line per status (Rerun shows String topics as raw text, so no markdown tables)
        lines = [f'ROBOT HEALTH: {EMOJI[worst]} {ICON[worst]}', '']
        for hw, name, level, message in sorted(rows, key=lambda r: (-(r[2] if r[2] != STALE else 0), r[0], r[1])):
            msg = ' '.join(message.split())
            lines.append(f'{EMOJI[level]} {ICON[level]:<5}  [{hw}]  {name}' + (f'  -  {msg}' if msg else ''))
        md = '\n'.join(lines)
        self._last_md = md
        # republished every 2 s (tiny): a viewer that connects later (Rewire / Rerun do not fetch latched history
        # over Zenoh) still gets the table within 2 s
        self.pub_md.publish(String(data=md))


def main():
    rclpy.init()
    node = TelemetryMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
