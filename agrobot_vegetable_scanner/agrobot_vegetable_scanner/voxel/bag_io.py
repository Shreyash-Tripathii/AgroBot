"""Read a survey bag: camera keyframes with their map-frame poses.

Two passes over the bag (images are big, so they are never all in memory): pass 1 loads every /tf, /tf_static,
the camera_info (and in simulation the ground-truth poses); pass 2 walks the images, looks up the camera pose in
the `map` frame at each image's stamp and keeps a frame only if the camera moved >= min_baseline or turned >=
min_rot_deg since the previous keyframe.

poses = "tf": T_map_camera from TF (EMRA map -> odom, EKF odom -> base, arm chain from /joint_states): what the real
                robot has.
poses = "relocalize": like "tf", but the bag's map -> odom (slam_toolbox as it was at the time, before later loop
                closures) is replaced by one re-derived offline against the final map (relocalize.py): pass the
                re-localised base poses as `reloc_poses` (N x 4: stamp ns, x, y, yaw of base_frame in map_frame).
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

from ..camera import undistort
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


def matrix_to_quat(R: np.ndarray) -> tuple:
    """(x, y, z, w) of a rotation matrix (Shepperd's method: stable for any angle, also 180 degrees)."""
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0.0:
        s = 2.0 * np.sqrt(tr + 1.0)
        w, x, y, z = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] >= R[1, 1] and R[0, 0] >= R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w, x, y, z = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] >= R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    return (float(x), float(y), float(z), float(w))


def pose2d_matrix(x: float, y: float, yaw: float) -> np.ndarray:
    T = np.eye(4)
    T[:2, :2] = [[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]]
    T[:2, 3] = (x, y)
    return T


def matrix_to_tf(T: np.ndarray, parent: str, child: str, ns: int):
    from builtin_interfaces.msg import Time
    from geometry_msgs.msg import TransformStamped
    t = TransformStamped()
    t.header.stamp = Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)
    t.header.frame_id, t.child_frame_id = parent, child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (float(v) for v in T[:3, 3])
    q = matrix_to_quat(T[:3, :3])
    t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
    return t


def detect_jumps(bag: str, map_frame: str = "map", odom_frame: str = "odom", min_xy: float = 0.03,
                 min_deg: float = 0.5) -> list:
    """Steps in the recorded map -> odom between consecutive messages (a slam_toolbox loop closure or a localizer
    re-fix): [(stamp ns, shift m, turn deg), ...] for every step of at least min_xy or min_deg."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if "/tf" not in types:
        return []
    reader.set_filter(rosbag2_py.StorageFilter(topics=["/tf"]))
    msg_type = get_message(types["/tf"])
    last, jumps = None, []
    while reader.has_next():
        _, data, _ = reader.read_next()
        for t in deserialize_message(data, msg_type).transforms:
            if t.header.frame_id != map_frame or t.child_frame_id != odom_frame:
                continue
            T = tf_to_matrix(t)
            if last is not None:
                d = float(np.linalg.norm(T[:2, 3] - last[:2, 3]))
                a = float(np.degrees(abs(np.arctan2(T[1, 0], T[0, 0]) - np.arctan2(last[1, 0], last[0, 0]))))
                a = min(a, 360.0 - a)
                if d >= min_xy or a >= min_deg:
                    jumps.append((stamp_ns(t.header.stamp), d, a))
            last = T
    return jumps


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


def scan_points(scan) -> np.ndarray:
    """(N x 3) valid returns of a LaserScan in its own frame (z = 0)."""
    r = np.asarray(scan.ranges, dtype=np.float64)
    a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
    ok = np.isfinite(r) & (r > scan.range_min) & (r < scan.range_max)
    return np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok]), np.zeros(int(ok.sum()))], axis=1)


@dataclass
class Survey:
    frames: list[Keyframe]
    K: tuple                    # (fx, fy, cx, cy) at the working resolution
    stats: dict


def load_survey(bag: str, poses: str = "tf", size=(320, 240), min_baseline: float = 0.03, min_rot_deg: float = 5.0,
                max_keyframes: int | None = None, map_frame: str = "map", camera_frame: str = "camera_optical_frame",
                base_frame: str = "base_footprint", gt_model: str = "agrobot", blur_sigma: float = 0.8,
                image_topic: str | None = None, reloc_poses: np.ndarray | None = None, log=print) -> Survey:
    buf = Buffer(cache_time=Duration(seconds=10 ** 6))
    reader, types = open_bag(bag)
    topic = image_topic or next((t for t in IMAGE_TOPICS if t in types), None)
    if topic is None:
        raise RuntimeError(f"no camera image topic in the bag (looked for {IMAGE_TOPICS}); topics: {sorted(types)}")
    info = None
    gt: list = []                       # (ns, 4x4 T_world_model)
    scans: list = []                    # (ns, LaserScan)
    n_tf = 0
    # ---- pass 1: TF, camera_info, ground truth
    while reader.has_next():
        name, data, rec_ns = reader.read_next()
        if name in ("/tf", "/tf_static"):
            for t in deserialize_message(data, get_message(types[name])).transforms:
                if poses == "relocalize" and t.header.frame_id == map_frame and t.child_frame_id == "odom":
                    continue                        # replaced below by the re-localised map -> odom
                (buf.set_transform_static if name == "/tf_static" else buf.set_transform)(t, "bag")
                n_tf += 1
        elif name == "/scan":
            msg = deserialize_message(data, get_message(types[name]))
            if stamp_ns(msg.header.stamp):
                scans.append((stamp_ns(msg.header.stamp), msg))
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
    if poses == "relocalize":
        if reloc_poses is None or not len(reloc_poses):
            raise RuntimeError("poses = relocalize needs reloc_poses (relocalize.py)")
        n_ok = 0
        for ns, x, y, yaw in reloc_poses:       # map -> odom = map -> base (re-localised) x (odom -> base)^-1
            ns = int(ns)
            try:
                T_ob = tf_to_matrix(buf.lookup_transform("odom", base_frame, rclpy.time.Time(nanoseconds=ns)))
            except TransformException:
                continue
            buf.set_transform(matrix_to_tf(pose2d_matrix(x, y, yaw) @ np.linalg.inv(T_ob), map_frame, "odom", ns),
                              "relocalize")
            n_ok += 1
        log(f"relocalize: map -> odom from {n_ok} re-localised poses")
    gt_ns = np.array([g[0] for g in gt]) if gt else None
    w0, h0 = info.width, info.height
    sx, sy = size[0] / w0, size[1] / h0
    K = (info.k[0] * sx, info.k[4] * sy, info.k[2] * sx, info.k[5] * sy)
    log(f"bag: {n_tf} TF transforms, camera {w0}x{h0} -> {size[0]}x{size[1]}, images on {topic}, poses = {poses}")

    scans.sort(key=lambda s: s[0])
    scan_ns = np.array([s[0] for s in scans])

    def world_from(frame: str, ns: int):
        """T_world_frame at time ns (raises TransformException; None before the first ground-truth pose)."""
        t = rclpy.time.Time(nanoseconds=int(ns))
        if poses != "gt":
            return tf_to_matrix(buf.lookup_transform(map_frame, frame, t))
        k = np.searchsorted(gt_ns, ns, side="right") - 1
        return None if k < 0 else gt[k][1] @ tf_to_matrix(buf.lookup_transform(base_frame, frame, t))

    def lidar_near(ns: int):
        """World points of the scan closest to ns (within 0.2 s), or None."""
        if not scans:
            return None
        i = int(np.searchsorted(scan_ns, ns))
        i = min((j for j in (i - 1, i) if 0 <= j < len(scans)), key=lambda j: abs(int(scan_ns[j]) - ns))
        if abs(int(scan_ns[i]) - ns) > 200_000_000:
            return None
        try:
            T = world_from(scans[i][1].header.frame_id, scan_ns[i])
        except TransformException:
            return None
        return None if T is None else scan_points(scans[i][1]) @ T[:3, :3].T + T[:3, 3]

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
        try:
            T = world_from(camera_frame, ns)
        except TransformException:
            n_no_tf += 1
            continue
        if T is None:
            continue
        if last is not None:
            moved = np.linalg.norm(T[:3, 3] - last[:3, 3])
            ang = np.degrees(np.arccos(np.clip((np.trace(last[:3, :3].T @ T[:3, :3]) - 1) / 2, -1, 1)))
            if moved < min_baseline and ang < min_rot_deg:
                continue
        bgr = decode_bgr(msg, types[name])
        if bgr is None:
            continue
        bgr = undistort(bgr, list(info.k), list(info.d))     # calibrated real camera: pinhole for the stereo
        bgr = cv2.resize(bgr, size, interpolation=cv2.INTER_AREA)
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY).astype(np.float32) / 255.0
        if blur_sigma > 0:
            gray = cv2.GaussianBlur(gray, (0, 0), blur_sigma)
        frames.append(Keyframe(gray=gray, pose=T, stamp=ns * 1e-9, rgb=np.ascontiguousarray(bgr[:, :, ::-1]),
                               lidar=lidar_near(ns)))
        last = T
        if max_keyframes and len(frames) >= max_keyframes:
            break
    stats = {"images": n_img, "keyframes": len(frames), "no_tf": n_no_tf, "tf_messages": n_tf}
    log(f"images {n_img}: {len(frames)} keyframes, {n_no_tf} skipped without TF")
    return Survey(frames, K, stats)
