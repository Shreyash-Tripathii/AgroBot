"""Camera helpers (ROS-free): a capture thread that only keeps the newest frame, and the intrinsics.

FrameGrabber reads frames as fast as the source delivers them and keeps only the newest one, so a slow consumer
(JPEG encode, network) drops frames instead of making the camera buffer back up and the stream lag behind.
"""
from __future__ import annotations

import threading
import time

import numpy as np
import yaml

# Logitech C270 estimate at 640 x 480 (used until the camera is calibrated, see the README)
C270_DEFAULT = {"width": 640, "height": 480, "k": (545.0, 545.0, 320.0, 240.0), "d": (0.0, 0.0, 0.0, 0.0, 0.0)}


class FrameGrabber:
    """read() runs in its own thread; latest() returns (frame, capture time, sequence number) of the newest frame.
    `pace_hz` > 0 throttles sources that are not paced by hardware (a video file)."""

    def __init__(self, read, pace_hz: float = 0.0, clock=time.time) -> None:
        self._read, self._pace, self._clock = read, pace_hz, clock
        self._lock = threading.Lock()
        self._item = (None, 0.0, 0)
        self.running = True
        self.ended = False
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        seq = 0
        while self.running:
            t0 = time.monotonic()
            ok, frame = self._read()
            if not ok:
                self.ended = True
                return
            seq += 1
            with self._lock:
                self._item = (frame, self._clock(), seq)
            if self._pace > 0:
                time.sleep(max(0.0, 1.0 / self._pace - (time.monotonic() - t0)))

    def latest(self):
        with self._lock:
            return self._item

    def stop(self) -> bool:
        """True when the reader thread has ended: only then may the caller release the capture device (a blocked
        read() racing cap.release() can crash V4L2)."""
        self.running = False
        self._thread.join(timeout=5.0)
        return not self._thread.is_alive()


def load_intrinsics(path: str | None, width: int, height: int) -> tuple:
    """(K 3x3 list-of-9, D list, calibrated?) for a width x height image. `path`: a camera_calibration YAML
    (ost.yaml); K is scaled when the calibration was made at another size, D is size independent."""
    if path:
        c = yaml.safe_load(open(path))
        cw, ch = c["image_width"], c["image_height"]
        k = c["camera_matrix"]["data"]
        fx, fy, cx, cy = k[0], k[4], k[2], k[5]
        d = list(c["distortion_coefficients"]["data"])
        calibrated = True
    else:
        cw, ch = C270_DEFAULT["width"], C270_DEFAULT["height"]
        fx, fy, cx, cy = C270_DEFAULT["k"]
        d = list(C270_DEFAULT["d"])
        calibrated = False
    sx, sy = width / cw, height / ch
    return [fx * sx, 0.0, cx * sx, 0.0, fy * sy, cy * sy, 0.0, 0.0, 1.0], d, calibrated


def undistort(gray_or_bgr: np.ndarray, k: list, d: list) -> np.ndarray:
    """Pinhole image (same K) from a distorted one; unchanged when all distortion coefficients are 0."""
    if not any(abs(x) > 1e-12 for x in d):
        return gray_or_bgr
    import cv2
    K = np.array(k, np.float64).reshape(3, 3)
    return cv2.undistort(gray_or_bgr, K, np.array(d, np.float64))


def board_pose(gray: np.ndarray, k: list, d: list, cols: int, rows: int, square: float):
    """Checkerboard pose in the optical frame: (centre of the inner-corner grid, unit normal towards the camera,
    rms reprojection error in px), or None when the board is not found. cols x rows: inner corners."""
    import cv2
    ok, c = cv2.findChessboardCornersSB(gray, (cols, rows), cv2.CALIB_CB_ACCURACY)
    if not ok:
        return None
    obj = np.array([[(i - (cols - 1) / 2) * square, (j - (rows - 1) / 2) * square, 0.0]
                    for j in range(rows) for i in range(cols)])
    K, D = np.array(k, np.float64).reshape(3, 3), np.array(d, np.float64)
    ok, rvec, tvec = cv2.solvePnP(obj, c.astype(np.float64), K, D, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        return None
    proj = cv2.projectPoints(obj, rvec, tvec, K, D)[0].reshape(-1, 2)
    err = float(np.sqrt(np.mean(np.sum((proj - c.reshape(-1, 2)) ** 2, axis=1))))
    t, n = tvec.ravel(), cv2.Rodrigues(rvec)[0][:, 2]
    return t, (-n if n @ t > 0 else n), err


def aim_error(predicted, measured, origin, axes: np.ndarray) -> tuple:
    """(pitch, yaw) in rad: how much further down and further left the real camera points than the model, from where
    the model puts a target (`predicted`, through TF) and where it really is (`measured`). `origin`: camera position,
    `axes`: camera_link rotation (x forward, y left, z up), all in one frame. Add them to camera_pitch / camera_yaw."""
    def angles(p):
        v = axes.T @ (np.asarray(p, float) - np.asarray(origin, float))
        return np.arctan2(v[2], np.hypot(v[0], v[1])), np.arctan2(v[1], v[0])
    (el_p, az_p), (el_m, az_m) = angles(predicted), angles(measured)
    return float(el_p - el_m), float(az_m - az_p)
