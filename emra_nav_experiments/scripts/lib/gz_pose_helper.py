#!/usr/bin/env python3
"""Sets entity poses in Gazebo for the harness, one JSON request per stdin line, one "ok" / "fail" answer per line.

It is a process of its own that lives as long as the simulator, so the set_pose service is discovered once and a request
takes milliseconds. The `gz service` command line tool does the discovery on every call (about 0.3 s, and every few
dozen calls it times out); requesting from the harness process itself hangs next to its pose subscriber.
"""
import json
import math
import sys

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node


def main():
    node = Node()
    for line in sys.stdin:
        d = json.loads(line)
        m = Pose()
        m.name = d['name']
        m.position.x, m.position.y, m.position.z = d['x'], d['y'], d['z']
        m.orientation.z, m.orientation.w = math.sin(d['yaw'] / 2), math.cos(d['yaw'] / 2)
        ok, rep = node.request(f'/world/{d["world"]}/set_pose', m, Pose, Boolean, 1000)
        print('ok' if ok and rep.data else 'fail', flush=True)


if __name__ == '__main__':
    main()
