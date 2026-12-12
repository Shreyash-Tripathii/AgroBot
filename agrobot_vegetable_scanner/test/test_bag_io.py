"""load_survey on a tiny synthetic bag: TF -> camera pose at the image stamp, keyframe spacing, intrinsics scaling."""
import numpy as np
import pytest

rosbag2_py = pytest.importorskip("rosbag2_py")
from builtin_interfaces.msg import Time  # noqa: E402
from geometry_msgs.msg import TransformStamped  # noqa: E402
from rclpy.serialization import serialize_message  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

from agrobot_vegetable_scanner.voxel.bag_io import load_survey  # noqa: E402


def tf(parent, child, x=0.0, ns=0, qz=0.0, qw=1.0, z=0.0):
    t = TransformStamped()
    t.header.stamp = Time(sec=ns // 10 ** 9, nanosec=ns % 10 ** 9)
    t.header.frame_id, t.child_frame_id = parent, child
    t.transform.translation.x, t.transform.translation.z = x, z
    t.transform.rotation.z, t.transform.rotation.w = qz, qw
    return t


def image(ns, value):
    m = Image(height=48, width=64, encoding="mono8", step=64)
    m.header.stamp = Time(sec=ns // 10 ** 9, nanosec=ns % 10 ** 9)
    m.header.frame_id = "camera_optical_frame"
    m.data = bytes([value]) * (64 * 48)
    return m


def write_bag(path):
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="sqlite3"), rosbag2_py.ConverterOptions("", ""))
    for i, (name, typ) in enumerate((("/tf", "tf2_msgs/msg/TFMessage"), ("/tf_static", "tf2_msgs/msg/TFMessage"),
                      ("/camera/image_raw", "sensor_msgs/msg/Image"), ("/camera/camera_info", "sensor_msgs/msg/CameraInfo"))):
        w.create_topic(rosbag2_py.TopicMetadata(id=i, name=name, type=typ, serialization_format="cdr"))
    info = CameraInfo(width=64, height=48)
    info.k = [50.0, 0.0, 32.0, 0.0, 50.0, 24.0, 0.0, 0.0, 1.0]
    w.write("/camera/camera_info", serialize_message(info), 0)
    # camera 0.1 m above and 0.2 m ahead of base_footprint, static; the base drives along x at 0.5 m/s
    w.write("/tf_static", serialize_message(TFMessage(transforms=[tf("base_footprint", "camera_optical_frame", x=0.2, z=0.1)])), 0)
    w.write("/camera/image_raw", serialize_message(image(0, 9)), 0)          # unstamped: tf2 would read 0 as "latest"
    for k in range(11):                                   # 10 Hz images (0.1 .. 1.1 s), 5 cm of travel per image
        ns = (k + 1) * 100_000_000
        w.write("/tf", serialize_message(TFMessage(transforms=[tf("map", "base_footprint", x=0.5 * ns / 1e9, ns=ns)])), ns)
        w.write("/camera/image_raw", serialize_message(image(ns, 20 * k)), ns)
    # an image with no TF yet (stamp after the last transform + beyond the buffer) must be skipped, not crash
    w.write("/camera/image_raw", serialize_message(image(5_000_000_000, 7)), 5_000_000_000)


def test_keyframes_poses_and_intrinsics(tmp_path):
    write_bag(tmp_path / "bag")
    s = load_survey(str(tmp_path / "bag"), poses="tf", size=(32, 24), min_baseline=0.08, blur_sigma=0.0, log=lambda *_: None)
    assert s.K == (25.0, 25.0, 16.0, 12.0)                              # 64x48 -> 32x24 halves the intrinsics
    xs = [f.pose[0, 3] for f in s.frames]
    # 5 cm per image and an 8 cm minimum baseline: images 0, 2, 4, 6, 8, 10 become keyframes (10 cm apart)
    assert len(s.frames) == 6 and np.allclose(np.diff(xs), 0.1, atol=1e-6)
    assert np.isclose(xs[0], 0.2 + 0.5 * 0.1)                           # camera 0.2 m ahead of the base, base at x = 0.05
    assert np.isclose(s.frames[0].pose[2, 3], 0.1)
    assert s.frames[0].gray.shape == (24, 32) and s.frames[0].gray.max() <= 1.0
    assert s.stats["no_tf"] == 2                                      # the unstamped image and the one after the TF ends


def write_slam_bag(path, map_odom_steps):
    """odom -> base drives along x at 0.5 m/s, camera 0.2 m ahead; map -> odom is published as `map_odom_steps`
    [(from ns, x offset)] (a slam_toolbox loop closure = a step)."""
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="sqlite3"), rosbag2_py.ConverterOptions("", ""))
    for i, (name, typ) in enumerate((("/tf", "tf2_msgs/msg/TFMessage"), ("/tf_static", "tf2_msgs/msg/TFMessage"),
                      ("/camera/image_raw", "sensor_msgs/msg/Image"), ("/camera/camera_info", "sensor_msgs/msg/CameraInfo"))):
        w.create_topic(rosbag2_py.TopicMetadata(id=i, name=name, type=typ, serialization_format="cdr"))
    info = CameraInfo(width=64, height=48)
    info.k = [50.0, 0.0, 32.0, 0.0, 50.0, 24.0, 0.0, 0.0, 1.0]
    w.write("/camera/camera_info", serialize_message(info), 0)
    w.write("/tf_static", serialize_message(TFMessage(transforms=[tf("base_footprint", "camera_optical_frame", x=0.2)])), 0)
    for k in range(21):
        ns = (k + 1) * 100_000_000
        off = [o for t0, o in map_odom_steps if ns >= t0][-1]
        w.write("/tf", serialize_message(TFMessage(transforms=[tf("odom", "base_footprint", x=0.5 * ns / 1e9, ns=ns),
                                                               tf("map", "odom", x=off, ns=ns)])), ns)
        w.write("/camera/image_raw", serialize_message(image(ns, 10 * k)), ns)


def test_detect_jumps_finds_a_loop_closure_step(tmp_path):
    from agrobot_vegetable_scanner.voxel.bag_io import detect_jumps
    write_slam_bag(tmp_path / "bag", [(0, 0.0), (1_000_000_000, 0.004), (1_500_000_000, 0.10)])
    j = detect_jumps(str(tmp_path / "bag"))
    assert len(j) == 1 and abs(j[0][1] - 0.096) < 1e-6 and j[0][0] == 1_500_000_000     # 4 mm creep is not a jump
    write_slam_bag(tmp_path / "flat", [(0, 0.0)])
    assert detect_jumps(str(tmp_path / "flat")) == []


def test_relocalize_replaces_the_recorded_map_odom(tmp_path):
    # recorded map -> odom is 0.3 m off (slam before its loop closure); the re-localised poses say the truth: the base
    # in map = its odometry pose. The camera must follow the re-localised poses, not the recorded map -> odom.
    write_slam_bag(tmp_path / "bag", [(0, 0.3)])
    reloc = np.array([[ns, 0.5 * ns / 1e9, 0.0, 0.0] for ns in range(100_000_000, 2_200_000_000, 100_000_000)])
    kw = dict(size=(32, 24), min_baseline=0.08, blur_sigma=0.0, log=lambda *_: None)
    tf_xs = [f.pose[0, 3] for f in load_survey(str(tmp_path / "bag"), poses="tf", **kw).frames]
    rl = load_survey(str(tmp_path / "bag"), poses="relocalize", reloc_poses=reloc, **kw)
    rl_xs = [f.pose[0, 3] for f in rl.frames]
    assert len(rl_xs) == len(tf_xs) > 5
    assert np.isclose(rl_xs[0], 0.2 + 0.05) and np.isclose(tf_xs[0], 0.2 + 0.05 + 0.3)


def test_matrix_quaternion_round_trip():
    from agrobot_vegetable_scanner.voxel.bag_io import matrix_to_quat, quat_to_matrix
    rng = np.random.default_rng(0)
    for q in rng.normal(size=(20, 4)):
        q /= np.linalg.norm(q)
        R = quat_to_matrix(*q)
        assert np.allclose(quat_to_matrix(*matrix_to_quat(R)), R, atol=1e-9)


def test_matrix_to_quat_round_trips_including_180_degrees():
    import numpy as np
    from agrobot_vegetable_scanner.voxel.bag_io import matrix_to_quat, quat_to_matrix
    rng = np.random.default_rng(0)
    axes = [(1, -1, 0), (1, 1, 0), (0, 1, -1), (1, 0, 0), (0, 0, 1)] + [tuple(rng.normal(size=3)) for _ in range(20)]
    for ax in axes:
        ax = np.asarray(ax, float) / np.linalg.norm(ax)
        for ang in (0.0, 0.7, 2.5, np.pi):
            q = (*(np.sin(ang / 2) * ax), np.cos(ang / 2))
            R = quat_to_matrix(*q)
            assert np.allclose(quat_to_matrix(*matrix_to_quat(R)), R, atol=1e-9)
