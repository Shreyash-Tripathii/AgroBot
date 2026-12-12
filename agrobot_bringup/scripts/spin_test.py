#!/usr/bin/env python3
"""Spin the robot on the spot and compare the wheel-odometry yaw with the IMU yaw.

The wheels measure what they turned; the IMU measures what the robot did. Their ratio is how much wider the
effective track of a skid-steer is than the one in use:  new_multiplier = current * wheel_yaw / imu_yaw.
Run on the hardware RPi with the robot on a clear spot (it turns about 150 degrees each way, four times). Ctrl-C stops it;
zeros are always sent at the end. Then set the printed multiplier as wheel_separation_multiplier in config/controllers.yaml
and wheel_separation = 0.22 x multiplier of the fuzzy_gain_scheduler, restart the hardware service and run it again
(the result should be about 1.00).
  ros2 run agrobot_bringup spin_test.py [current_multiplier] [rates, e.g. 1.0,1.5] [seconds per spin]
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

CUR = float(sys.argv[1]) if len(sys.argv) > 1 else 1.0
RATES = [float(x) for x in (sys.argv[2] if len(sys.argv) > 2 else '1.0,1.5').split(',')]
SECS = float(sys.argv[3]) if len(sys.argv) > 3 else 3.0
MAX_RATE, MAX_TURN = 1.6, 2.6        # safety: never command faster; abort a spin past this many rad


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Acc:
    """Unwrapped yaw change."""

    def __init__(self):
        self.last = None
        self.total = 0.0

    def add(self, y):
        if self.last is not None:
            self.total += math.atan2(math.sin(y - self.last), math.cos(y - self.last))
        self.last = y


rclpy.init()
node = rclpy.create_node('spin_test')
pub = node.create_publisher(Twist, '/cmd_vel', 10)
imu, wheel = Acc(), Acc()
gyro = []
node.create_subscription(Imu, '/imu/data_game', lambda m: (imu.add(yaw(m.orientation)), gyro.append(m.angular_velocity.z)),
                         qos_profile_sensor_data)
node.create_subscription(Odometry, '/agrobot_base_controller/odom', lambda m: wheel.add(yaw(m.pose.pose.orientation)), 10)


def send(w, secs):
    t_end = time.time() + secs
    while time.time() < t_end:
        m = Twist()
        m.angular.z = w
        pub.publish(m)
        rclpy.spin_once(node, timeout_sec=0.05)


def spin_ok():
    return abs(imu.total - start_imu) < MAX_TURN


t0 = time.time()
while time.time() - t0 < 3 and (imu.last is None or wheel.last is None):
    rclpy.spin_once(node, timeout_sec=0.1)
if imu.last is None or wheel.last is None:
    sys.exit('no IMU or wheel odometry: nothing sent')

results = []
try:
    for rate in RATES:
        for sign in (+1, -1):
            w = max(-MAX_RATE, min(MAX_RATE, sign * rate))
            send(0.0, 1.0)
            start_imu, start_wheel = imu.total, wheel.total
            gyro.clear()
            t_end = time.time() + SECS
            while time.time() < t_end and spin_ok():
                send(w, 0.1)
            send(0.0, 1.5)                                   # let it come to rest
            di, dw = imu.total - start_imu, wheel.total - start_wheel
            g = sorted(abs(x) for x in gyro)
            results.append((w, di, dw))
            print(f'cmd {w:+.2f} rad/s for {SECS:.0f} s: IMU {math.degrees(di):+7.1f} deg, wheels {math.degrees(dw):+7.1f} deg, '
                  f'wheels/IMU {dw / di if abs(di) > 0.05 else float("nan"):.2f}, '
                  f'IMU rate while spinning (median) {g[len(g) // 2] if g else 0:.2f} rad/s', flush=True)
finally:
    for _ in range(10):
        pub.publish(Twist())
        time.sleep(0.05)
    rclpy.shutdown()

good = [(w, di, dw) for w, di, dw in results if abs(di) > 0.2]
if good:
    ratio = sum(abs(dw) for _, _, dw in good) / sum(abs(di) for _, di, _ in good)
    print(f'\nwheels turned {ratio:.2f}x what the IMU saw  ->  wheel_separation_multiplier {CUR:.2f} -> {CUR * ratio:.2f}')
    print('(spins: ' + ', '.join(f'{w:+.1f}: {abs(dw) / abs(di):.2f}' for w, di, dw in good) + ')')
else:
    print('\nthe robot barely turned (stalled): no estimate; try higher rates, e.g.  spin_test.py 1.0 1.4')
