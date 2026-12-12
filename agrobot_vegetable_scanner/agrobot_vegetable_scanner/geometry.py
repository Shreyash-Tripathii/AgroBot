"""Monocular ray geometry (ROS-free): where a detection is in the map.

A detection's pixel (u, v) defines a ray from the camera centre. With the camera pose in the map frame, the vegetable
is where that ray first meets the 3D voxel map of the field (Locator with a VoxelMap, the normal case), or, legacy,
where it meets the nearest hand-measured crop-row plane.
"""
from __future__ import annotations

import os
from dataclasses import dataclass, field

import numpy as np
import yaml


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


class Locator:
    """Map point of a detection box: ray-cast into the voxel map (5 rays over the inner half of the box, median
    depth + fruit_radius), or the legacy row planes when no voxel map is given."""

    def __init__(self, voxels=None, planes: list[RowPlane] | None = None, d_max: float = 2.0,
                 fruit_radius: float = 0.035, ground_z: float = 0.03, fruit_size: float = 0.07,
                 size_fallback: bool = True) -> None:
        self.voxels, self.planes = voxels, planes or []
        self.d_max, self.fruit_radius, self.ground_z = d_max, fruit_radius, ground_z
        # box width -> expected distance (pinhole: w_px = fx * size / d); 0 disables the size check
        self.fruit_size, self.size_fallback = fruit_size, size_fallback

    @property
    def ready(self) -> bool:
        return self.voxels is not None or bool(self.planes)

    def locate(self, origin: np.ndarray, rot: np.ndarray, cam: tuple, u: float, v: float, w: float = 0.0,
               h: float = 0.0) -> tuple[np.ndarray, str] | None:
        """(map point, what it hit) or None. rot / origin: camera optical frame in the map; cam: fx, fy, cx, cy."""
        centre = rot @ pixel_ray(u, v, *cam)
        if self.voxels is not None:
            offs = ((0, 0), (-0.25, 0), (0.25, 0), (0, -0.25), (0, 0.25))
            rays = [rot @ pixel_ray(u + du * w, v + dv * h, *cam) for du, dv in offs]
            size = max(w, h)
            d_exp = cam[0] * self.fruit_size / size if self.fruit_size > 0 and size > 1 else None
            p = self.voxels.locate(origin, rays, centre, self.d_max, self.fruit_radius, self.ground_z, d_exp)
            if p is not None:
                return p, "voxel map"
            if d_exp is not None and self.size_fallback and d_exp <= self.d_max:
                # the fruit is not in the map (a hole): its size alone says how far it is (monocular, coarser)
                return origin + (d_exp + self.fruit_radius) * centre, "box size (not in the voxel map)"
            return None
        hit = intersect_rows(origin, centre, self.planes, self.d_max)
        return None if hit is None else (hit[0], hit[1].name)


def make_locator(voxel_map: str, row_planes: str, d_max: float, fruit_radius: float, ground_z: float,
                 log=print, fruit_size: float = 0.07, size_fallback: bool = True) -> Locator:
    """The voxel map when `voxel_map` (dir or voxels.npz) is set, else the row planes of `row_planes` (YAML)."""
    if voxel_map:
        from .voxel.raycast import VoxelMap
        vm = VoxelMap.load(os.path.expanduser(voxel_map))
        log(f"locating detections in the voxel map {voxel_map} ({len(vm)} occupied voxels of {vm.res * 100:.0f} cm)")
        return Locator(voxels=vm, d_max=d_max, fruit_radius=fruit_radius, ground_z=ground_z, fruit_size=fruit_size,
                       size_fallback=size_fallback)
    cfg = yaml.safe_load(open(row_planes)) if row_planes else {}
    planes = [RowPlane.from_dict(k, v) for k, v in (cfg or {}).get("planes", {}).items()]
    log(f"locating detections on {len(planes)} row planes (legacy, {row_planes or 'none'})")
    return Locator(planes=planes, d_max=d_max)
