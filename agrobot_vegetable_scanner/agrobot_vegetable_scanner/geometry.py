"""Monocular ray / crop-row-plane geometry (ROS-free).

A detection's pixel (u, v) defines a ray from the camera centre. With the camera pose in the map frame and
the crop rows modelled as vertical planes, the vegetable lies where that ray meets the nearest row plane.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


def pixel_ray(u: float, v: float, fx: float, fy: float, cx: float, cy: float) -> np.ndarray:
    """Unit ray through pixel (u, v) in the optical frame (z forward, x right, y down)."""
    d = np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
    return d / np.linalg.norm(d)


def quat_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    """Rotation matrix of a unit quaternion (x, y, z, w)."""
    n = x * x + y * y + z * z + w * w
    s = 2.0 / n if n > 0 else 0.0
    return np.array([
        [1 - s * (y * y + z * z), s * (x * y - z * w), s * (x * z + y * w)],
        [s * (x * y + z * w), 1 - s * (x * x + z * z), s * (y * z - x * w)],
        [s * (x * z - y * w), s * (y * z + x * w), 1 - s * (x * x + y * y)],
    ])


@dataclass
class RowPlane:
    """Vertical crop-row plane: point p0, unit normal n (any direction), optional extent limits in map."""

    name: str
    p0: np.ndarray
    normal: np.ndarray
    x_range: tuple[float, float] | None = None   # accept hits only within these map x / z limits
    y_range: tuple[float, float] | None = None
    z_range: tuple[float, float] | None = None
    extra: dict = field(default_factory=dict)

    @staticmethod
    def from_dict(name: str, d: dict) -> "RowPlane":
        n = np.asarray(d["normal"], dtype=float)
        return RowPlane(name=name, p0=np.asarray(d["point"], dtype=float), normal=n / np.linalg.norm(n),
                        x_range=tuple(d["x_range"]) if "x_range" in d else None,
                        y_range=tuple(d["y_range"]) if "y_range" in d else None,
                        z_range=tuple(d["z_range"]) if "z_range" in d else None)

    def contains(self, p: np.ndarray) -> bool:
        for rng, val in ((self.x_range, p[0]), (self.y_range, p[1]), (self.z_range, p[2])):
            if rng is not None and not (rng[0] <= val <= rng[1]):
                return False
        return True


def intersect_plane(origin: np.ndarray, direction: np.ndarray, plane: RowPlane) -> float | None:
    """Ray parameter t of the hit (point = origin + t * direction), None if the ray is parallel."""
    denom = float(np.dot(direction, plane.normal))
    if abs(denom) < 1e-9:
        return None
    return float(np.dot(plane.p0 - origin, plane.normal)) / denom


def intersect_rows(origin: np.ndarray, direction: np.ndarray, planes: list[RowPlane],
                   d_max: float) -> tuple[np.ndarray, RowPlane, float] | None:
    """Nearest valid hit of the ray on any row plane: 0 < t <= d_max and inside the plane's limits."""
    best = None
    for pl in planes:
        t = intersect_plane(origin, direction, pl)
        if t is None or t <= 0.0 or t > d_max:
            continue
        p = origin + t * direction
        if not pl.contains(p):
            continue
        if best is None or t < best[2]:
            best = (p, pl, t)
    return best
