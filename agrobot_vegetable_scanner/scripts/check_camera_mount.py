#!/usr/bin/env python3
"""Camera mount check: put the calibration checkerboard FLAT ON THE FLOOR in front of the robot, tilt the camera down
(wrist about 0.7 rad) and run this on the hardware RPi. It prints where the camera + URDF + joint angles say the board
is; with --ahead / --left (tape measure) also the error and the camera_pitch / camera_yaw correction.

  ros2 run agrobot_vegetable_scanner check_camera_mount.py --ahead 0.30 --left 0.0
"""
import argparse
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage
from tf2_ros import Buffer, TransformException, TransformListener

from agrobot_vegetable_scanner.camera import aim_error, board_pose
from agrobot_vegetable_scanner.geometry import quat_to_matrix

BUMPER_FRONT = 0.147   # m, front face of the bumper ahead of base_footprint (meshes/front_bumper.dae)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ahead", type=float, help="tape: bumper front face -> centre of the board, forward (m)")
    ap.add_argument("--left", type=float, default=0.0, help="tape: board centre left of the robot's centre line (m)")
    ap.add_argument("--height", type=float, default=0.0, help="board surface above the floor (m), e.g. its backing")
    ap.add_argument("--cols", type=int, default=9, help="inner corners")
    ap.add_argument("--rows", type=int, default=7, help="inner corners")
    ap.add_argument("--square", type=float, default=0.0207, help="square side (m)")
    ap.add_argument("--frames", type=int, default=15)
    args, ros_args = ap.parse_known_args()

    rclpy.init(args=ros_args)
    node = rclpy.create_node("check_camera_mount")
    tf = Buffer()
    TransformListener(tf, node)
    state = {"info": None, "img": None}
    node.create_subscription(CameraInfo, "/camera/camera_info", lambda m: state.update(info=m), qos_profile_sensor_data)
    node.create_subscription(CompressedImage, "/camera/image_raw/compressed", lambda m: state.update(img=m),
                             qos_profile_sensor_data)

    found, images, deadline = [], 0, time.time() + 30.0
    while len(found) < args.frames and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if state["img"] is None or state["info"] is None:
            continue
        msg, state["img"] = state["img"], None
        images += 1
        gray = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_GRAYSCALE)
        pose = board_pose(gray, list(state["info"].k), list(state["info"].d), args.cols, args.rows, args.square)
        if pose is not None:
            found.append(pose)
    if len(found) < 3:
        print(f"board not found ({len(found)} of {images} images). No images: is the hardware service running? "
              f"Otherwise check in Foxglove that the WHOLE board ({args.cols} x {args.rows} inner corners) is in view.")
        return 1

    frames = {}
    try:
        for name in ("camera_optical_frame", "camera_link"):
            t = tf.lookup_transform("base_footprint", name, rclpy.time.Time()).transform
            frames[name] = (quat_to_matrix(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w),
                            np.array([t.translation.x, t.translation.y, t.translation.z]))
    except TransformException as e:
        print(f"no TF from base_footprint to the camera: {e}")
        return 1
    R, p = frames["camera_optical_frame"]
    centre = R @ np.median([f[0] for f in found], axis=0) + p
    normal = R @ np.median([f[1] for f in found], axis=0)
    normal /= np.linalg.norm(normal)
    tilt = np.degrees(np.arccos(np.clip(normal[2], -1.0, 1.0)))
    axes = frames["camera_link"][0]
    down = np.degrees(np.arcsin(np.clip(-axes[2, 0], -1.0, 1.0)))

    print(f"{len(found)} detections, reprojection error {np.median([f[2] for f in found]):.2f} px, "
          f"camera {p[2] * 100:.0f} cm high, looking {down:.0f} deg down")
    print(f"the robot thinks the board centre is: {(centre[0] - BUMPER_FRONT) * 100:5.1f} cm ahead of the bumper, "
          f"{centre[1] * 100:+5.1f} cm left, {centre[2] * 100:+5.1f} cm above the floor")
    print(f"board tilt against the floor: {tilt:.1f} deg (flat board: should be near 0)")
    if args.ahead is None:
        print("measure the same with a tape and pass --ahead <m> --left <m> for the error and the correction")
        return 0

    measured = np.array([BUMPER_FRONT + args.ahead, args.left, args.height])
    e = (centre - measured) * 100
    pitch, yaw = aim_error(centre, measured, p, axes)
    print(f"error (robot - tape): {e[0]:+.1f} cm forward, {e[1]:+.1f} cm left, {e[2]:+.1f} cm up")
    if np.linalg.norm(e) < 2.0:
        print("OK: within 2 cm, leave the mount as it is")
    else:
        print(f"the real camera points {np.degrees(pitch):+.1f} deg further down and {np.degrees(yaw):+.1f} deg further "
              f"left than the model.\n-> in agrobot_description/urdf/agrobot_arm_params.xacro ADD {pitch:+.3f} to "
              f"camera_pitch and {yaw:+.3f} to camera_yaw (rad)")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
