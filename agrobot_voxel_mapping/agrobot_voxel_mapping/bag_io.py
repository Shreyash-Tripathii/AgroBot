"""Read a survey bag: camera keyframes with their map-frame poses.

Two passes over the bag (images are big, so they are never all in memory): pass 1 loads every /tf, /tf_static,
the camera_info (and in simulation the ground-truth poses); pass 2 walks the images, looks up the camera pose in
the `map` frame at each image's stamp and keeps a frame only if the camera moved >= min_baseline or turned >=
min_rot_deg since the previous keyframe.

poses = "tf": T_map_camera from TF (EMRA map -> odom, EKF odom -> base, arm chain from /joint_states): what the real
                robot has.
poses = "gt": simulation only: T_world_base from /ground_truth/poses x T_base_camera from TF: separates the stereo
                error from the localisation error.
"""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np
import rclpy.time
import rosbag2_py
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from tf2_ros import Buffer, TransformException

from .mvs import Keyframe

IMAGE_TOPICS = ("/camera/image_raw", "/camera/image_raw/compressed")


def quat_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    n = x * x + y * y + z * z + w * w
    s = 2.0 / n if n > 0 else 0.0
    return np.array([
        [1 - s * (y * y + z * z), s * (x * y - z * w), s * (x * z + y * w)],
        [s * (x * y + z * w), 1 - s * (x * x + z * z), s * (y * z - x * w)],
        [s * (x * z - y * w), s * (y * z + x * w), 1 - s * (x * x + y * y)]])


def tf_to_matrix(t) -> np.ndarray:
    """4x4 from a geometry_msgs TransformStamped."""
    T = np.eye(4)
    q, tr = t.transform.rotation, t.transform.translation
    T[:3, :3] = quat_to_matrix(q.x, q.y, q.z, q.w)
    T[:3, 3] = (tr.x, tr.y, tr.z)
    return T


def stamp_ns(stamp) -> int:
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def open_bag(path: str) -> tuple[rosbag2_py.SequentialReader, dict]:
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path), rosbag2_py.ConverterOptions("", ""))
    return reader, {t.name: t.type for t in reader.get_all_topics_and_types()}


def decode_bgr(msg, encoding_type: str) -> np.ndarray | None:
    """uint8 HxWx3 BGR from a sensor_msgs Image / CompressedImage (mono images become grey BGR)."""
    if "Compressed" in encoding_type:
        return cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
    gray = decode_gray(msg, encoding_type)
    if gray is None:
        return None
    if msg.encoding in ("rgb8", "rgba8"):
        ch = 3 if msg.encoding == "rgb8" else 4
        img = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step // ch, ch)[:, :msg.width, :3]
        return np.ascontiguousarray(img[:, :, ::-1])
    if msg.encoding in ("bgr8", "bgra8"):
        ch = 3 if msg.encoding == "bgr8" else 4
        return np.ascontiguousarray(np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step // ch, ch)[:, :msg.width, :3])
    return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)


def decode_gray(msg, encoding_type: str) -> np.ndarray | None:
    """uint8 HxW gray from a sensor_msgs Image / CompressedImage."""
    if "Compressed" in encoding_type:
        return cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_GRAYSCALE)
    ch = {"rgb8": 3, "bgr8": 3, "mono8": 1, "rgba8": 4, "bgra8": 4}.get(msg.encoding)
    if ch is None:
        return None
    img = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step // ch, ch)[:, :msg.width]
    if ch == 1:
        return img[:, :, 0].copy()
    code = {"rgb8": cv2.COLOR_RGB2GRAY, "bgr8": cv2.COLOR_BGR2GRAY, "rgba8": cv2.COLOR_RGBA2GRAY,
            "bgra8": cv2.COLOR_BGRA2GRAY}[msg.encoding]
    return cv2.cvtColor(np.ascontiguousarray(img), code)


@dataclass
class Survey:
    frames: list[Keyframe]
    K: tuple                    # (fx, fy, cx, cy) at the working resolution
    stats: dict


def load_survey(bag: str, poses: str = "tf", size=(320, 240), min_baseline: float = 0.03, min_rot_deg: float = 5.0,
                max_keyframes: int | None = None, map_frame: str = "map", camera_frame: str = "camera_optical_frame",
                base_frame: str = "base_footprint", gt_model: str = "agrobot", blur_sigma: float = 0.8,
                image_topic: str | None = None, log=print) -> Survey:
    buf = Buffer(cache_time=Duration(seconds=10 ** 6))
    reader, types = open_bag(bag)
    topic = image_topic or next((t for t in IMAGE_TOPICS if t in types), None)
    if topic is None:
        raise RuntimeError(f"no camera image topic in the bag (looked for {IMAGE_TOPICS}); topics: {sorted(types)}")
    info = None
    gt: list = []                       # (ns, 4x4 T_world_model)
    n_tf = 0
    # ---- pass 1: TF, camera_info, ground truth
    while reader.has_next():
        name, data, rec_ns = reader.read_next()
        if name in ("/tf", "/tf_static"):
            for t in deserialize_message(data, get_message(types[name])).transforms:
                (buf.set_transform_static if name == "/tf_static" else buf.set_transform)(t, "bag")
                n_tf += 1
        elif name == "/camera/camera_info" and info is None:
            info = deserialize_message(data, get_message(types[name]))
        elif poses == "gt" and name == "/ground_truth/poses":
            msg = deserialize_message(data, get_message(types[name]))
            # ros_gz_bridge sends neither frame names nor stamps for gz poses: the first pose is the robot model
            # (named when present) and the time is the bag's receive time (the survey is recorded with sim time)
            named = [t for t in msg.transforms if t.child_frame_id == gt_model]
            t = named[0] if named else (msg.transforms[0] if msg.transforms else None)
            if t is not None:
                gt.append((stamp_ns(t.header.stamp) or rec_ns, tf_to_matrix(t)))
    if info is None:
        raise RuntimeError("no /camera/camera_info in the bag")
    if poses == "gt" and not gt:
        raise RuntimeError(f"no '{gt_model}' pose in /ground_truth/poses")
    gt_ns = np.array([g[0] for g in gt]) if gt else None
    w0, h0 = info.width, info.height
    sx, sy = size[0] / w0, size[1] / h0
    K = (info.k[0] * sx, info.k[4] * sy, info.k[2] * sx, info.k[5] * sy)
    log(f"bag: {n_tf} TF transforms, camera {w0}x{h0} -> {size[0]}x{size[1]}, images on {topic}, poses = {poses}")

    # ---- pass 2: images -> keyframes
    reader, types = open_bag(bag)
    frames: list[Keyframe] = []
    n_img = n_no_tf = 0
    last = None
    while reader.has_next():
        name, data, _ = reader.read_next()
        if name != topic:
            continue
        n_img += 1
        msg = deserialize_message(data, get_message(types[name]))
        ns = stamp_ns(msg.header.stamp)
        if ns == 0:                    # tf2 reads time 0 as "latest transform": a wrong pose, so skip unstamped frames
            n_no_tf += 1
            continue
        t = rclpy.time.Time(nanoseconds=ns)
        try:
            if poses == "gt":
                k = np.searchsorted(gt_ns, ns, side="right") - 1
                if k < 0:
                    continue
                T_bc = tf_to_matrix(buf.lookup_transform(base_frame, camera_frame, t))
                T = gt[k][1] @ T_bc
            else:
                T = tf_to_matrix(buf.lookup_transform(map_frame, camera_frame, t))
        except TransformException:
            n_no_tf += 1
            continue
        if last is not None:
            moved = np.linalg.norm(T[:3, 3] - last[:3, 3])
            ang = np.degrees(np.arccos(np.clip((np.trace(last[:3, :3].T @ T[:3, :3]) - 1) / 2, -1, 1)))
            if moved < min_baseline and ang < min_rot_deg:
                continue
        bgr = decode_bgr(msg, types[name])
        if bgr is None:
            continue
        bgr = cv2.resize(bgr, size, interpolation=cv2.INTER_AREA)
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY).astype(np.float32) / 255.0
        if blur_sigma > 0:
            gray = cv2.GaussianBlur(gray, (0, 0), blur_sigma)
        frames.append(Keyframe(gray=gray, pose=T, stamp=ns * 1e-9, rgb=np.ascontiguousarray(bgr[:, :, ::-1])))
        last = T
        if max_keyframes and len(frames) >= max_keyframes:
            break
    stats = {"images": n_img, "keyframes": len(frames), "no_tf": n_no_tf, "tf_messages": n_tf}
    log(f"images {n_img}: {len(frames)} keyframes, {n_no_tf} skipped without TF")
    return Survey(frames, K, stats)
