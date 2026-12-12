#!/usr/bin/env python3
"""In the running sim (sim_validation.launch.py mission:=false stack:=emra [voxel_map:=<dir>]): how many obstacle cells do
the costmaps show at the beds, and what is in MoveIt's scene? Drives the robot to (2.6, 0) and compares before / after.

  ros2 run agrobot_vegetable_scanner check_costmaps.py <label> [--save-dir DIR]
Run it once with and once without voxel_map:= and compare. The bed geometry is the sim world's (agricultural_row)."""
import json, math, sys, time
import numpy as np, rclpy, yaml
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import RobotState, PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene, GetStateValidity
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import JointState

import argparse
ap = argparse.ArgumentParser()
ap.add_argument("label")
ap.add_argument("--save-dir", default="")
args = ap.parse_args()
label = args.label
rclpy.init(); nav = BasicNavigator("check")
nav.waitUntilNav2Active(localizer="emra_localizer")
BEDS = [(1.0, 5.4, 0.47, 0.77), (1.0, 5.4, -0.77, -0.47)]      # x0, x1, |y| faces (both beds)
def grab(topic, transient=False, timeout=15.0):
    got = []
    q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL if transient else DurabilityPolicy.VOLATILE,
                   reliability=ReliabilityPolicy.RELIABLE)
    sub = nav.create_subscription(OccupancyGrid, topic, got.append, q)
    t = time.time()
    while not got and time.time() - t < timeout: rclpy.spin_once(nav, timeout_sec=0.2)
    nav.destroy_subscription(sub)
    return got[0] if got else None
def lethal_in_beds(m, thr=99):
    if m is None: return None
    a = np.array(m.data, np.int16).reshape(m.info.height, m.info.width)
    ys, xs = np.nonzero(a >= thr)
    wx = m.info.origin.position.x + (xs + 0.5) * m.info.resolution
    wy = m.info.origin.position.y + (ys + 0.5) * m.info.resolution
    n = sum(int(((wx >= x0) & (wx <= x1) & (wy >= y0) & (wy <= y1)).sum()) for x0, x1, y0, y1 in BEDS)
    ys2, xs2 = np.nonzero(a == 100)                       # true lethal (not inflation) right at the lane-facing bed faces
    wx2 = m.info.origin.position.x + (xs2 + 0.5) * m.info.resolution
    wy2 = m.info.origin.position.y + (ys2 + 0.5) * m.info.resolution
    strip = int(((wx2 >= 1.0) & (wx2 <= 5.4) & (np.abs(wy2) >= 0.44) & (np.abs(wy2) <= 0.54)).sum())
    return {"lethal_in_beds": n, "lethal_at_bed_faces": strip, "lethal_total": int(len(xs)), "window": [round(m.info.origin.position.x, 2), round(m.info.origin.position.y, 2), m.info.width, m.info.height]}
out = {"label": label}
vo = grab("/voxel_obstacles", transient=True, timeout=4.0)
out["voxel_obstacles_cells"] = int((np.array(vo.data) == 100).sum()) if vo else None
out["local_before"] = lethal_in_beds(grab("/local_costmap/costmap"))
# drive up the lane so the beds are inside the local costmap, then compare
g = PoseStamped(); g.header.frame_id = "map"; g.header.stamp = nav.get_clock().now().to_msg()
g.pose.position.x, g.pose.position.y, g.pose.orientation.w = 2.6, 0.0, 1.0
nav.goToPose(g)
while not nav.isTaskComplete(): rclpy.spin_once(nav, timeout_sec=0.5)
out["drive"] = str(nav.getResult())
time.sleep(3.0)
out["local_at_2.6"] = lethal_in_beds(grab("/local_costmap/costmap"))
gm = grab("/global_costmap/costmap", transient=True)
out["global_at_2.6"] = lethal_in_beds(gm)
if args.save_dir:
    np.save(args.save_dir + "/global_%s.npy" % label, np.array(gm.data, np.int16).reshape(gm.info.height, gm.info.width))
# MoveIt planning scene
cli = nav.create_client(GetPlanningScene, "/get_planning_scene"); cli.wait_for_service(5.0)
req = GetPlanningScene.Request(); req.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
fut = cli.call_async(req); rclpy.spin_until_future_complete(nav, fut, timeout_sec=10)
objs = {o.id: len(o.primitives) for o in fut.result().scene.world.collision_objects} if fut.result() else {}
out["moveit_objects"] = objs
# arm states that collide with the voxel boxes (contact pairs involving voxel_map)
vcli = nav.create_client(GetStateValidity, "/check_state_validity"); vcli.wait_for_service(5.0)
rng = np.random.default_rng(1); names = ["arm_base_yaw_joint", "arm_shoulder_pitch_joint", "arm_wrist_pitch_joint"]
hits = 0; invalid = 0; n = 250
for _ in range(n):
    st = RobotState(); st.joint_state = JointState(name=names, position=[float(x) for x in rng.uniform(-1.5, 1.5, 3)])
    r = GetStateValidity.Request(robot_state=st, group_name="arm"); f = vcli.call_async(r)
    rclpy.spin_until_future_complete(nav, f, timeout_sec=5)
    if f.result() is None: continue
    invalid += (not f.result().valid)
    hits += any("voxel_map" in (c.contact_body_1, c.contact_body_2) for c in f.result().contacts)
out["arm_states"] = {"sampled": n, "invalid": invalid, "colliding_with_voxel_map": hits}
print("RESULT " + json.dumps(out))
