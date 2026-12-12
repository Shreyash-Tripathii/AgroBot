#!/usr/bin/env python3
"""With sim.launch.py (moveit) and voxel_map_server serving make_test_wall.py's map (frame:=odom) running: sample random
arm poses and count how many MoveIt rejects because of the voxel boxes.

  ros2 run agrobot_vegetable_scanner check_moveit_wall.py [--samples 300]
"""
import argparse
import json
import time

import numpy as np
import rclpy
from moveit_msgs.msg import PlanningSceneComponents, RobotState
from moveit_msgs.srv import GetPlanningScene, GetStateValidity
from rclpy.node import Node
from sensor_msgs.msg import JointState

ap = argparse.ArgumentParser()
ap.add_argument("--samples", type=int, default=300)
a = ap.parse_args()
rclpy.init()
n = Node("check_moveit_wall")
scene = n.create_client(GetPlanningScene, "/get_planning_scene")
valid = n.create_client(GetStateValidity, "/check_state_validity")
scene.wait_for_service(60.0)
valid.wait_for_service(60.0)


def objects():
    req = GetPlanningScene.Request()
    req.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
    f = scene.call_async(req)
    rclpy.spin_until_future_complete(n, f, timeout_sec=10)
    return {o.id: len(o.primitives) for o in f.result().scene.world.collision_objects}


t = time.time()
while "voxel_map" not in objects() and time.time() - t < 60:
    time.sleep(1.0)
out = {"planning_scene_objects": objects()}
rng = np.random.default_rng(2)
names = ["arm_base_yaw_joint", "arm_shoulder_pitch_joint", "arm_wrist_pitch_joint"]
invalid = hits = 0
for _ in range(a.samples):
    st = RobotState()
    st.joint_state = JointState(name=names, position=[float(x) for x in rng.uniform(-1.5, 1.5, 3)])
    f = valid.call_async(GetStateValidity.Request(robot_state=st, group_name="arm"))
    rclpy.spin_until_future_complete(n, f, timeout_sec=5)
    r = f.result()
    if r is None:
        continue
    invalid += not r.valid
    hits += any("voxel_map" in (c.contact_body_1, c.contact_body_2) for c in r.contacts)
out.update(sampled=a.samples, rejected=invalid, rejected_because_of_voxel_map=hits)
print(json.dumps(out))
