"""load_survey on a tiny synthetic bag: TF -> camera pose at the image stamp, keyframe spacing, intrinsics scaling."""
import numpy as np
import pytest

rosbag2_py = pytest.importorskip("rosbag2_py")
from builtin_interfaces.msg import Time  # noqa: E402
from geometry_msgs.msg import TransformStamped  # noqa: E402
from rclpy.serialization import serialize_message  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

from agrobot_voxel_mapping.bag_io import load_survey  # noqa: E402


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
