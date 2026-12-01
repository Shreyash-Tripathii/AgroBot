#!/usr/bin/env python3
"""read the topics we need from a rosbag2 (mcap) directory without ROS nodes"""
import math, numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
def yaw_of(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
def read_bag(path):
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}; out = {'amcl': [], 'cmd': [], 'scan_t': [], 'scan': [], 'plans': [], 'status': []}
    while r.has_next():
        topic, data, t = r.read_next(); ts = t * 1e-9
        if topic not in ('/amcl_pose', '/cmd_vel', '/scan', '/plan', '/navigate_to_pose/_action/status'): continue
        m = deserialize_message(data, get_message(types[topic]))
        if topic == '/amcl_pose':
            p = m.pose.pose; c = m.pose.covariance; out['amcl'].append((ts, p.position.x, p.position.y, yaw_of(p.orientation), math.sqrt(max(c[0], 0)), math.sqrt(max(c[7], 0)), math.sqrt(max(c[35], 0))))
        elif topic == '/cmd_vel': out['cmd'].append((ts, m.linear.x, m.angular.z))
        elif topic == '/scan': out['scan_t'].append(ts); out['scan'].append(np.array(m.ranges, np.float32)); out['angle'] = (m.angle_min, m.angle_increment)
        elif topic == '/plan':
            if m.poses: out['plans'].append((ts, np.array([[q.pose.position.x, q.pose.position.y] for q in m.poses])))
        else: out['status'].append((ts, [s.status for s in m.status_list]))
    for k in ('amcl', 'cmd'): out[k] = np.array(out[k])
    out['scan_t'] = np.array(out['scan_t']); out['scan'] = np.array(out['scan'])
    return out
