#!/usr/bin/env python3
"""T1: controller and AMCL per-call time by replaying a recorded run (rosbag of /clock /scan /tf /odom) - no Gazebo.

  bench_replay.py --run <results>/F1/runs/A_r0_DEFAULT --what EMRA_C,MPPI,AMCL --calls 200 --out calls.csv
Controllers: controller_server alone (local costmap from the replayed scans), FollowPath on the recorded plan; the
commands go nowhere. AMCL: map_server + amcl with the recorded start pose; call time = scan received -> amcl_pose.
"""
import argparse
import json
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from lib import configs, geom, rosio          # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--run', required=True)
    ap.add_argument('--what', default='EMRA_C,MPPI,AMCL')
    ap.add_argument('--calls', type=int, default=200)
    ap.add_argument('--out', required=True)
    ap.add_argument('--start-offset', type=float, default=18.0, help='seconds into the bag (skips the standstill)')
    a = ap.parse_args()
    run = os.path.abspath(a.run)
    info = json.load(open(os.path.join(run, 'plan.json')))
    res = json.load(open(os.path.join(run, 'result.json')))
    env = res['env']
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    rosio.ros_env()
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import FollowPath
    from nav_msgs.msg import Path
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    from geometry_msgs.msg import PoseWithCovarianceStamped
    rosio.init_rclpy()
    p = rosio.make_probe()
    rows = []
    work = os.path.join(os.path.dirname(os.path.abspath(a.out)), 'replay')
    os.makedirs(work, exist_ok=True)
    # for AMCL the recorded map->odom must not be replayed: the bag's /tf is relayed without it
    tf_pub = p.create_publisher(TFMessage, '/tf', 100)
    drop_map = [False]

    def relay(m):
        keep = [t for t in m.transforms if not (drop_map[0] and t.header.frame_id == 'map')]
        if keep:
            tf_pub.publish(TFMessage(transforms=keep))
    p.create_subscription(TFMessage, '/tf_bag', relay, 100)
    scans, lat = {}, []
    p.create_subscription(LaserScan, '/scan', lambda m: scans.__setitem__((m.header.stamp.sec, m.header.stamp.nanosec), time.perf_counter()),
                          qos_profile_sensor_data)

    def on_pose(m):
        t = scans.get((m.header.stamp.sec, m.header.stamp.nanosec))
        if t is not None:
            lat.append((time.perf_counter() - t) * 1e3)
    p.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', on_pose, 10)

    for what in a.what.split(','):
        rosio.kill_leftovers(rosio.NAV_PROCS)
        p.spin(1.0)                  # the last transforms of the previous replay arrive before they are forgotten: this
        p.clear_tf()                 # replay may start at an earlier bag time (else a TF_OLD_DATA flood)
        p.reset_records()
        lat.clear()
        d = os.path.join(work, what)
        os.makedirs(d, exist_ok=True)
        bag = ['ros2', 'bag', 'play', os.path.join(run, 'bag'), '--start-offset', str(a.start_offset if what != 'AMCL' else 0.0),
               '--remap', '/tf:=/tf_bag', '/amcl_pose:=/amcl_pose_recorded']
        player = server = None
        try:
            if what == 'AMCL':
                drop_map[0] = True
                params, _ = configs.build(localizer='AMCL', initial_pose=info['start'])
                cfg = configs.write(params, os.path.join(d, 'nav2.yaml'))
                server = rosio.Proc(['ros2', 'launch', rosio.LAUNCH, f'params:={cfg}', f'map:={geom.map_yaml_of(env)}', 'loc:=amcl'],
                                    os.path.join(d, 'nav.log'))
                player = rosio.Proc(bag, os.path.join(d, 'bag.log'))
                t0, cpu0 = time.time(), None
                while len(lat) < a.calls and player.alive() and time.time() - t0 < 300:
                    p.spin(0.002)
                    if lat and cpu0 is None:
                        cpu0, w0 = rosio.cpu_seconds(['lib/nav2_amcl/amcl']), time.time()
                cpu = 100 * (rosio.cpu_seconds(['lib/nav2_amcl/amcl']) - cpu0) / max(time.time() - w0, 1e-3) if cpu0 is not None else None
                rows += [('AMCL', 'update', v, cpu) for v in lat[:a.calls]]
            else:
                drop_map[0] = False
                params, _ = configs.build(controller=what)
                params = {k: params[k] for k in ('controller_server', 'local_costmap')}
                params['controller_server']['ros__parameters']['progress_checker']['movement_time_allowance'] = 1000.0
                cfg = configs.write(params, os.path.join(d, 'nav2.yaml'))
                player = rosio.Proc(bag, os.path.join(d, 'bag.log'))
                server = rosio.Proc(['ros2', 'run', 'nav2_controller', 'controller_server', '--ros-args', '--params-file', cfg,
                                     '-p', 'use_sim_time:=true', '-r', '/cmd_vel:=/cmd_vel_replay'], os.path.join(d, 'nav.log'))
                mgr = rosio.Proc(['ros2', 'run', 'nav2_lifecycle_manager', 'lifecycle_manager', '--ros-args', '-r', '__node:=lifecycle_manager_replay',
                                  '-p', 'use_sim_time:=true', '-p', 'autostart:=true', '-p', 'node_names:=[controller_server]'], os.path.join(d, 'mgr.log'))
                try:
                    t0 = time.time()
                    while not p.is_active('controller_server'):
                        if time.time() - t0 > 60:
                            raise TimeoutError('controller_server did not become active')
                        p.spin(0.1)
                    ac = p.ActionClient(p, FollowPath, 'follow_path')
                    ac.wait_for_server(timeout_sec=10)
                    path = Path()
                    path.header.frame_id = 'map'
                    for x, y in info['plan']:
                        s = PoseStamped()
                        s.header.frame_id = 'map'
                        s.pose.position.x, s.pose.position.y = x, y
                        path.poses.append(s)
                    g = info['goal']
                    path.poses[-1].pose.orientation.z, path.poses[-1].pose.orientation.w = math.sin(g[2] / 2), math.cos(g[2] / 2)
                    goal = FollowPath.Goal()
                    goal.path, goal.controller_id, goal.goal_checker_id = path, 'FollowPath', 'general_goal_checker'
                    pending, cpu0, w0 = None, rosio.cpu_seconds(['lib/nav2_controller/controller_server']), time.time()
                    last_send = 0.0
                    while len(p.cycles) < a.calls and player.alive() and time.time() - t0 < 300:
                        p.spin(0.002)
                        if time.time() - last_send > 1.0 and (pending is None or (pending.done() and (not pending.result().accepted or
                                                                                      pending.result().status >= 4))):
                            pending, last_send = ac.send_goal_async(goal), time.time()
                    cpu = 100 * (rosio.cpu_seconds(['lib/nav2_controller/controller_server']) - cpu0) / max(time.time() - w0, 1e-3)
                    rows += [(what, 'cycle', c[1], cpu) for c in p.cycles[:a.calls]]
                finally:
                    mgr.stop(3.0)
        finally:
            for proc in (player, server):
                if proc:
                    proc.stop(3.0)
            rosio.kill_leftovers(rosio.NAV_PROCS + ['ros2 bag play'])
        print(f'{what}: {sum(1 for r in rows if r[0] == what)} calls timed', flush=True)
    new = not os.path.isfile(a.out)
    with open(a.out, 'a') as f:
        if new:
            f.write('plugin,mode,call_ms,cpu_pct\n')
        f.writelines(f'{r[0]},{r[1]},{r[2]:.4f},{"" if r[3] is None else round(r[3], 2)}\n' for r in rows)
    p.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
