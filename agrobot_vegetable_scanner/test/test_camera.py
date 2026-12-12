"""Camera helpers: the newest-frame grabber never blocks the source, intrinsics from a calibration YAML, undistortion."""
import time

import numpy as np
import yaml

from agrobot_vegetable_scanner.camera import FrameGrabber, aim_error, board_pose, load_intrinsics, undistort


def test_grabber_keeps_only_the_newest_frame_and_never_waits_for_the_consumer():
    n = {"i": 0}

    def read():                                     # a 200 Hz source
        time.sleep(0.005)
        n["i"] += 1
        return (True, n["i"]) if n["i"] < 400 else (False, None)

    g = FrameGrabber(read)
    time.sleep(0.3)                                 # a consumer that is busy for 0.3 s
    frame, stamp, seq = g.latest()
    assert seq >= 30 and frame == seq               # the source ran on: newest frame, not the first queued one
    while not g.ended:
        time.sleep(0.01)
    assert g.latest()[2] == 399
    g.stop()


def test_paced_source_is_throttled():
    g = FrameGrabber(lambda: (True, 1), pace_hz=20.0)
    time.sleep(0.5)
    seq = g.latest()[2]
    g.stop()
    assert 7 <= seq <= 13


def test_intrinsics_from_calibration_are_scaled_to_the_capture_size(tmp_path):
    cal = {"image_width": 1280, "image_height": 720, "distortion_model": "plumb_bob",
           "camera_matrix": {"rows": 3, "cols": 3, "data": [1000.0, 0, 640.0, 0, 1000.0, 360.0, 0, 0, 1]},
           "distortion_coefficients": {"rows": 1, "cols": 5, "data": [-0.1, 0.02, 0.0, 0.0, 0.0]}}
    f = tmp_path / "ost.yaml"
    f.write_text(yaml.safe_dump(cal))
    k, d, ok = load_intrinsics(str(f), 640, 360)
    assert ok and k[0] == 500.0 and k[2] == 320.0 and k[5] == 180.0 and d[0] == -0.1
    k, d, ok = load_intrinsics(None, 640, 360)
    assert not ok and abs(k[0] - 545.0) < 1e-9 and abs(k[4] - 545.0 * 0.75) < 1e-9


def test_undistort_uses_k_and_d_and_skips_a_pinhole_camera():
    import cv2
    k = [300.0, 0, 160.0, 0, 300.0, 120.0, 0, 0, 1]
    d = [-0.3, 0.1, 0.0, 0.0, 0.0]
    img = (np.random.default_rng(0).random((240, 320)) * 255).astype(np.uint8)
    assert np.array_equal(undistort(img, k, d), cv2.undistort(img, np.array(k).reshape(3, 3), np.array(d)))
    assert undistort(img, k, [0.0] * 5) is img                     # no distortion: untouched


def test_board_pose_finds_a_rendered_board():
    import cv2
    cols, rows, sq, s, m = 9, 7, 0.0207, 40, 40           # inner corners, square (m), px per square, margin (px)
    tex = np.full(((rows + 1) * s + 2 * m, (cols + 1) * s + 2 * m), 255, np.uint8)
    for j in range(rows + 1):
        for i in range(cols + 1):
            if (i + j) % 2 == 0:
                tex[m + j * s:m + (j + 1) * s, m + i * s:m + (i + 1) * s] = 0
    k = [657.5, 0.0, 282.3, 0.0, 657.5, 163.5, 0.0, 0.0, 1.0]
    a = np.radians(20)                                    # board turned 20 deg about the optical y axis, 0.5 m away
    R = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
    t = np.array([0.02, -0.01, 0.5])
    tex_to_board = np.array([[sq / s, 0, -m * sq / s - (cols + 1) / 2 * sq],
                             [0, sq / s, -m * sq / s - (rows + 1) / 2 * sq], [0, 0, 1]])
    H = np.array(k).reshape(3, 3) @ np.column_stack([R[:, 0], R[:, 1], t]) @ tex_to_board
    img = cv2.warpPerspective(tex, H, (640, 360), borderValue=255)
    centre, normal, err = board_pose(img, k, [0.0] * 5, cols, rows, sq)
    assert np.linalg.norm(centre - t) < 0.003 and err < 0.5
    assert abs(abs(normal @ R[:, 2]) - 1) < 0.002 and normal @ t < 0        # faces the camera


def test_aim_error_recovers_a_camera_pointing_lower_and_more_left_than_modelled():
    target = np.array([1.0, 0.0, 0.0])                    # level camera model at the origin, target straight ahead
    pitch, yaw = 0.05, 0.03                               # the real camera looks 0.05 rad lower, 0.03 rad more left
    # the real camera sees the target at elevation +pitch and azimuth -yaw; the model puts it there
    seen = np.array([np.cos(pitch) * np.cos(-yaw), np.cos(pitch) * np.sin(-yaw), np.sin(pitch)])
    dp, dy = aim_error(seen, target, np.zeros(3), np.eye(3))
    assert abs(dp - pitch) < 1e-9 and abs(dy - yaw) < 1e-9
