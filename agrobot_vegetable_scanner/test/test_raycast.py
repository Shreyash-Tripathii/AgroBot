"""Fruit location in the voxel map: first surface along the rays, soil rejection, holes, misses."""
import numpy as np

from agrobot_vegetable_scanner.geometry import Locator
from agrobot_vegetable_scanner.voxel.raycast import VoxelMap

RES = 0.02
ORIGIN = np.array([-0.5, -1.0, -0.2])
SHAPE = (100, 100, 60)                     # x -0.5..1.5, y -1..1, z -0.2..1.0
# optical frame (z forward, x right, y down) -> map (x forward, y left, z up): camera looking along +x
R_OPT = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
CAM = (250.0, 250.0, 160.0, 120.0)


def wall(x=1.0, z_lo=0.0, z_hi=0.8, hole=None):
    """Occupied voxels of a wall facing the camera at map x = `x`; hole = (y, z, radius) left empty."""
    i = int(np.floor((x - ORIGIN[0]) / RES))
    js, ks = np.meshgrid(np.arange(SHAPE[1]), np.arange(SHAPE[2]), indexing="ij")
    centres = ORIGIN + (np.stack([np.full(js.size, i), js.ravel(), ks.ravel()], 1) + 0.5) * RES
    keep = (centres[:, 2] >= z_lo) & (centres[:, 2] <= z_hi)
    if hole is not None:
        keep &= np.hypot(centres[:, 1] - hole[0], centres[:, 2] - hole[1]) > hole[2]
    return np.stack([np.full(js.size, i), js.ravel(), ks.ravel()], 1)[keep]


def vm(occ):
    return VoxelMap(occ, ORIGIN, RES, SHAPE)


def test_first_surface_and_fruit_centre():
    m = vm(wall(x=1.0))
    origin = np.array([0.0, 0.0, 0.4])
    d = m.first_hits(origin, [[1.0, 0.0, 0.0]], d_max=2.0, ground_z=0.03)
    assert abs(d[0] - 1.0) <= RES                                   # the wall's near face
    loc = Locator(voxels=m, fruit_radius=0.035, fruit_size=0.0)
    p, what = loc.locate(origin, R_OPT, CAM, 160.0, 120.0, 40.0, 40.0)
    assert what == "voxel map"
    assert abs(p[0] - (1.0 + 0.035)) <= RES and abs(p[1]) < 1e-6 and abs(p[2] - 0.4) < 1e-6


def test_soil_below_ground_z_is_not_a_hit():
    m = vm(wall(x=1.0, z_lo=-0.2, z_hi=0.02))                       # only "soil" voxels
    looking_down = np.array([1.0, 0.0, -0.4]) / np.linalg.norm([1.0, 0.0, -0.4])
    assert np.isnan(m.first_hits([0.0, 0.0, 0.4], [looking_down], 2.0, ground_z=0.03)[0])


def test_hole_on_the_centre_ray_uses_the_median_of_the_others():
    # the centre ray goes through a hole to a second wall 0.5 m further back; the 4 other rays see the near wall
    m = vm(np.concatenate([wall(x=1.0, hole=(0.0, 0.4, 0.03)), wall(x=1.4)]))
    p, _ = Locator(voxels=m, fruit_radius=0.0, fruit_size=0.0).locate(np.array([0.0, 0.0, 0.4]), R_OPT, CAM, 160.0, 120.0, 80.0, 80.0)
    assert abs(p[0] - 1.0) <= 2 * RES


def test_miss_and_legacy_planes():
    empty = vm(np.zeros((0, 3), int))
    assert Locator(voxels=empty, size_fallback=False).locate(np.zeros(3), R_OPT, CAM, 160, 120, 20, 20) is None
    assert Locator(voxels=empty, fruit_size=0.0).locate(np.zeros(3), R_OPT, CAM, 160, 120, 20, 20) is None
    assert not Locator().ready


def test_box_size_rejects_the_bed_behind_a_missing_fruit_and_falls_back_to_the_size():
    # the fruit (7 cm, box 35 px at fx 250 -> 0.5 m away) is missing from the map; the ray only finds a wall at 1.0 m
    m = vm(wall(x=1.0))
    origin = np.array([0.0, 0.0, 0.4])
    p, what = Locator(voxels=m, fruit_radius=0.0).locate(origin, R_OPT, CAM, 160.0, 120.0, 35.0, 35.0)
    assert what.startswith("box size") and abs(p[0] - 0.5) < 1e-6           # placed by its size, not on the wall
    assert Locator(voxels=m, size_fallback=False).locate(origin, R_OPT, CAM, 160, 120, 35, 35) is None
    # a box that fits the wall distance (17.5 px -> 1.0 m) keeps the voxel hit
    p, what = Locator(voxels=m, fruit_radius=0.0).locate(origin, R_OPT, CAM, 160.0, 120.0, 17.5, 17.5)
    assert what == "voxel map" and abs(p[0] - 1.0) <= RES


def test_first_surface_inside_the_box_size_window_wins():
    # the ray crosses a leaf (0.20 m, nearer than half the size estimate), the fruit (0.50 m) and the bed (1.00 m);
    # a 7 cm box of 65 px at fx 465 says ~0.50 m: the leaf is skipped, the fruit is the first surface in the window
    occ = np.concatenate([wall(x=0.20, z_lo=0.38, z_hi=0.42), wall(x=0.50), wall(x=1.00)])
    m = vm(occ)
    cam = (465.0, 465.0, 160.0, 120.0)
    p, what = Locator(voxels=m, fruit_radius=0.0).locate(np.array([0.0, 0.0, 0.4]), R_OPT, cam, 160.0, 120.0, 65.0, 65.0)
    assert what == "voxel map" and abs(p[0] - 0.50) <= RES
    hits = m.surface_hits([0.0, 0.0, 0.4], [[1.0, 0.0, 0.0]], 2.0, 0.03)[0]
    assert len(hits) == 3 and abs(hits[0] - 0.20) <= RES          # every surface the ray enters is listed
