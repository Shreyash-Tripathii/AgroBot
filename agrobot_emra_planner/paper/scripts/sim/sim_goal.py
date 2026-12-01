#!/usr/bin/env python3
"""sim_goal.py ENV : send q1's goal with Nav2's default BT to the RUNNING sim autonomy stack; print status, error code, recoveries, time, planner messages seen"""
import math, sys, time, yaml
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
env = sys.argv[1]; Q = yaml.safe_load(open(f'/home/shreyash/emra_results/env_{env}/queries.yaml'))['q1']; goal = Q['goal']
rclpy.init(); n = Node('sim_goal', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)]); amcl = [None]
n.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda m: amcl.__setitem__(0, (m.pose.pose.position.x, m.pose.pose.position.y)), QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
ac = ActionClient(n, NavigateToPose, 'navigate_to_pose'); print('action server:', ac.wait_for_server(timeout_sec=40))
t0 = time.time()
while amcl[0] is None and time.time() - t0 < 15: rclpy.spin_once(n, timeout_sec=0.1)
S = yaml.safe_load(open(f'/home/shreyash/emra_results/env_{env}/queries.yaml'))['q1']['start']
e0 = math.hypot(amcl[0][0] - S[0], amcl[0][1] - S[1]) if amcl[0] else float('nan')
print('AMCL pose at start:', None if amcl[0] is None else tuple(round(v, 2) for v in amcl[0]), f'| true S1 error {100*e0:.0f} cm', '-> MISLOCALIZED, run invalid' if e0 > 0.5 else '-> ok')
g = NavigateToPose.Goal(); g.pose.header.frame_id = 'map'; g.pose.pose.position.x, g.pose.pose.position.y = goal[0], goal[1]; g.pose.pose.orientation.w = 1.0
rec = [0]; fb = lambda m: rec.__setitem__(0, max(rec[0], m.feedback.number_of_recoveries))
f = ac.send_goal_async(g, feedback_callback=fb); rclpy.spin_until_future_complete(n, f, timeout_sec=10); gh = f.result(); ts = n.get_clock().now().nanoseconds * 1e-9
r = gh.get_result_async(); w0 = time.time()
while not r.done() and time.time() - w0 < 200: rclpy.spin_once(n, timeout_sec=0.1)
if not r.done(): print('TIMEOUT (200 s wall) - cancelling'); gh.cancel_goal_async(); sys.exit(0)
res = r.result(); dt = n.get_clock().now().nanoseconds * 1e-9 - ts
err = math.hypot(amcl[0][0] - goal[0], amcl[0][1] - goal[1]) if amcl[0] else float('nan')
print(f'RESULT env {env}: status {res.status} (4=SUCCEEDED, 5=CANCELED, 6=ABORTED) error_code {res.result.error_code} recoveries {rec[0]} sim-time {dt:.1f} s goal error {err:.2f} m')
