#!/usr/bin/env python3
"""Generate the agricultural-row test world (seeded, reproducible) and everything that must match it.

Writes:
  worlds/agricultural_row.sdf       gz-sim world: sun + shadows, textured soil, two raised beds along +x with leafy
                                    plants (partial occlusions) and colored capsicums on the lane-facing side
  worlds/ground_truth.yaml          true map-frame position, colour and expected maturity of every capsicum
  ../agrobot_vegetable_scanner/config/row_planes_sim.yaml   the two vertical row planes through the capsicum faces
                                    (legacy registry input; --row-planes-out; default world only)
  models/agro_textures/...          procedural PBR textures (soil, bed soil, leaf)
  worlds/agricultural_row_map.{pgm,yaml}   occupancy map for Nav2 (beds + fence + landmarks)

Layout (robot spawns at the origin facing +x, the lane runs along y = 0):
  beds y = +-bed_y, x in [x0, x0 + length]; capsicum centres at |y| = face_y (the row planes); fence and landmarks
  around the field for lidar localisation. Map frame = world frame.

  python3 generate_row_world.py [--seed 3]
"""
from __future__ import annotations

import argparse
import math
import os
import random
from pathlib import Path

import cv2
import numpy as np
import yaml
from PIL import Image, ImageDraw

PKG = Path(__file__).resolve().parents[1]
# capsicum colour -> (RGB, expected maturity stage of the colour pipeline)
COLOURS = {"red": ((0.78, 0.06, 0.04), "ripe"), "yellow": ((0.95, 0.78, 0.05), "ripe"),
           "orange": ((0.95, 0.42, 0.03), "ripe")}


# ---------------------------------------------------------------- textures
GT: list = []        # every solid the world contains, in world coordinates (-> worlds/gt_geometry.yaml)


def _gt(kind, x, y, z, rpy, size, group):
    GT.append({"kind": kind, "pos": [round(float(x), 4), round(float(y), 4), round(float(z), 4)],
               "rpy": [round(float(a), 4) for a in rpy], "size": [round(float(a), 4) for a in size], "group": group})


def noise(rng: np.random.Generator, size: int, octaves=(4, 16, 64)) -> np.ndarray:
    out = np.zeros((size, size))
    for k, o in enumerate(octaves):
        small = rng.random((o, o))
        img = Image.fromarray((small * 255).astype(np.uint8)).resize((size, size), Image.BICUBIC)
        out += np.asarray(img, float) / 255.0 / (k + 1)
    return (out - out.min()) / (np.ptp(out) + 1e-9)


def write_textures(root: Path, rng: np.random.Generator) -> None:
    tex = root / "materials" / "textures"
    tex.mkdir(parents=True, exist_ok=True)
    (root / "model.config").write_text(
        "<?xml version='1.0'?>\n<model><name>agro_textures</name><version>1.0</version>"
        "<sdf version='1.9'>model.sdf</sdf><description>procedural textures</description></model>\n")
    (root / "model.sdf").write_text("<?xml version='1.0'?>\n<sdf version='1.9'><model name='agro_textures'>"
                                    "<static>true</static><link name='l'/></model></sdf>\n")
    # Soil with detail at every scale (clods, pebbles, grit): stereo (and real soil) needs texture to match on. The
    # chroma stays low on purpose: the colour detector must not mistake lit soil for an orange capsicum.
    for old in ("soil.png", "bed_soil.png"):
        (tex / old).unlink(missing_ok=True)
    for name, base, mean, contrast, size in (("soil", (0.36, 0.33, 0.30), 0.40, 0.55, 1024),
                                             ("bed_soil", (0.32, 0.29, 0.26), 0.30, 0.55, 512)):
        n = np.zeros((size, size))
        for k, o in enumerate((6, 16, 48, 128, 320, 800)):            # octaves: 30 cm .. 2 mm on a 2 m tile
            if o > size:
                continue
            n += cv2.resize(rng.random((o, o)).astype(np.float32), (size, size), interpolation=cv2.INTER_CUBIC) * 0.75 ** k
        n = (n - n.mean()) / n.std()
        spk = cv2.GaussianBlur((rng.random((size, size)) < 0.015).astype(np.float32) * rng.normal(0, 1, (size, size)).astype(np.float32),
                               (0, 0), 1.3)
        n += 6.0 * spk / (spk.std() + 1e-9) * 0.35                    # pebbles / grit
        lum = np.clip(mean * (1 + contrast * n / 2.0), 0.08, 1.0)[..., None]
        rgb = np.clip(lum * (np.array(base) / np.mean(base)), 0, 1)
        Image.fromarray((rgb * 255).astype(np.uint8)).save(tex / f"{name}.jpg", quality=90)
    n = noise(rng, 256, (8, 32))[..., None]
    leaf = np.clip(np.array((0.16, 0.40, 0.10)) + (n - 0.5) * 0.12, 0, 1)
    Image.fromarray((leaf * 255).astype(np.uint8)).save(tex / "leaf.png")


# ---------------------------------------------------------------- SDF snippets
def pbr(rgb, roughness, albedo=None, spec=0.1) -> str:
    c = f"{rgb[0]:.3f} {rgb[1]:.3f} {rgb[2]:.3f} 1"
    amap = f"<albedo_map>model://agro_textures/materials/textures/{albedo}</albedo_map>" if albedo else ""
    return (f"<material><ambient>{c}</ambient><diffuse>{c}</diffuse><specular>{spec} {spec} {spec} 1</specular>"
            f"<pbr><metal>{amap}<roughness>{roughness}</roughness><metalness>0.0</metalness></metal></pbr></material>")


def ground_tiles(mat: str, x0=-3.0, x1=9.0, y0=-3.0, y1=3.0, tile=2.0) -> str:
    """Soil texture tiles (UV 0..1 over each tile, so the detail is ~1 mm / px) over the fenced field."""
    out = []
    for i in range(int(round((x1 - x0) / tile))):
        for j in range(int(round((y1 - y0) / tile))):
            out.append(f'      <visual name="soil_{i}_{j}"><pose>{x0 + (i + 0.5) * tile:.2f} {y0 + (j + 0.5) * tile:.2f} 0 0 0 0</pose>'
                       f'<geometry><plane><normal>0 0 1</normal><size>{tile} {tile}</size></plane></geometry>{mat}</visual>\n')
    return "".join(out)


def bed(name, x, y, z, sx, sy, sz, mat, seg=0.4, yaw=0.0) -> str:
    """Raised bed: one collision box and visuals in `seg` m segments (a texture stretched over 4.4 m has no detail)."""
    _gt("box", x, y, z, (0, 0, yaw), (sx, sy, sz), "bed")
    n = max(1, int(round(sx / seg)))
    w = sx / n
    vis = "".join(
        f"<visual name='v{k}'><pose>{-sx / 2 + (k + 0.5) * w:.3f} 0 0 0 0 0</pose><geometry><box><size>{w:.3f} {sy:.3f} {sz:.3f}"
        f"</size></box></geometry>{mat}</visual>" for k in range(n))
    return (f"    <model name='{name}'><static>true</static><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4g}</pose><link name='link'>"
            f"<collision name='c'><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>"
            f"{vis}</link></model>\n")


def box(name, x, y, z, sx, sy, sz, mat, yaw=0.0, collide=True) -> str:
    _gt("box", x, y, z, (0, 0, yaw), (sx, sy, sz), name.split("_")[0])
    g = f"<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>"
    col = f"<collision name='c'>{g}</collision>" if collide else ""
    return (f"    <model name='{name}'><static>true</static><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.3f}</pose>"
            f"<link name='link'>{col}<visual name='v'>{g}{mat}</visual></link></model>\n")


def cylinder(name, x, y, z, r, h, mat, collide=True) -> str:
    _gt("cylinder", x, y, z, (0, 0, 0), (r, h), name.split("_")[0])
    g = f"<geometry><cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder></geometry>"
    col = f"<collision name='c'>{g}</collision>" if collide else ""
    return (f"    <model name='{name}'><static>true</static><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose>"
            f"<link name='link'>{col}<visual name='v'>{g}{mat}</visual></link></model>\n")


def plant(name, x, y, side, rnd: random.Random, height: float, occlude_at=None) -> str:
    """Stem + leaves (flattened ellipsoids). occlude_at: world (x, y, z) of a capsicum to half-cover with a leaf
    placed between it and the lane."""
    leaf_mat = pbr((0.18, 0.45, 0.12), 0.55, "leaf.png", 0.15)
    vis = [f"<visual name='stem'><pose>0 0 {height / 2:.3f} 0 0 0</pose><geometry><cylinder><radius>0.008</radius>"
           f"<length>{height:.3f}</length></cylinder></geometry>{pbr((0.25, 0.42, 0.15), 0.7)}</visual>"]
    _gt("cylinder", x, y, height / 2, (0, 0, 0), (0.008, height), "stem")
    for k in range(rnd.randint(9, 14)):
        a = rnd.uniform(0, 2 * math.pi)
        r = rnd.uniform(0.03, 0.09)
        z = rnd.uniform(0.25, 1.0) * height
        lroll, lpitch = rnd.uniform(-0.6, 0.6), rnd.uniform(-0.6, 0.6)
        lrx, lry = rnd.uniform(0.045, 0.07), rnd.uniform(0.02, 0.035)
        _gt("ellipsoid", x + r * math.cos(a), y + r * math.sin(a), z, (round(lroll, 2), round(lpitch, 2), round(a, 2)),
            (round(lrx, 3), round(lry, 3), 0.004), "leaf")
        vis.append(f"<visual name='leaf{k}'><pose>{r * math.cos(a):.3f} {r * math.sin(a):.3f} {z:.3f} "
                   f"{lroll:.2f} {lpitch:.2f} {a:.2f}</pose>"
                   f"<geometry><ellipsoid><radii>{lrx:.3f} {lry:.3f} 0.004"
                   f"</radii></ellipsoid></geometry>{leaf_mat}</visual>")
    if occlude_at is not None:   # one leaf in front of the fruit (towards the lane), offset so ~half stays visible
        ox, oy, oz = occlude_at
        dy = oy - side * 0.05 - y                  # 5 cm on the lane side of the fruit, in plant coordinates
        ox_off, oyaw = rnd.choice((-0.03, 0.03)), rnd.uniform(-0.3, 0.3)
        _gt("ellipsoid", ox + ox_off, y + dy, oz, (1.5708, 0, round(oyaw, 2)), (0.05, 0.035, 0.004), "leaf")
        vis.append(f"<visual name='occluder'><pose>{ox - x + ox_off:.3f} {dy:.3f} {oz:.3f} "
                   f"1.5708 0 {oyaw:.2f}</pose><geometry><ellipsoid><radii>0.05 0.035 0.004"
                   f"</radii></ellipsoid></geometry>{leaf_mat}</visual>")
    col = (f"<collision name='c'><pose>0 0 {height / 2:.3f} 0 0 0</pose><geometry><cylinder><radius>0.06</radius>"
           f"<length>{height:.3f}</length></cylinder></geometry></collision>")
    return (f"    <model name='{name}'><static>true</static><pose>{x:.3f} {y:.3f} 0 0 0 0</pose>"
            f"<link name='link'>{col}{''.join(vis)}</link></model>\n")


def capsicum(name, x, y, z, colour) -> str:
    _gt("ellipsoid", x, y, z, (0, 0, 0), (0.034, 0.034, 0.042), "capsicum")
    _gt("cylinder", x, y, z + 0.045, (0, 0, 0), (0.006, 0.016), "capsicum")
    rgb = COLOURS[colour][0]
    return (f"    <model name='{name}'><static>true</static><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose><link name='link'>"
            f"<visual name='fruit'><geometry><ellipsoid><radii>0.034 0.034 0.042</radii></ellipsoid></geometry>"
            f"{pbr(rgb, 0.22, spec=0.5)}</visual>"
            f"<visual name='calyx'><pose>0 0 0.045 0 0 0</pose><geometry><cylinder><radius>0.006</radius>"
            f"<length>0.016</length></cylinder></geometry>{pbr((0.2, 0.4, 0.12), 0.6)}</visual></link></model>\n")


HEADER = """<?xml version="1.0"?>
<!-- GENERATED by agrobot_gazebo/scripts/generate_row_world.py ({args}). Do not edit by hand. -->
<sdf version="1.9">
  <world name="{name}">
    <physics name="1ms" type="dart"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <gravity>0 0 -9.81</gravity>
    <scene><ambient>0.45 0.47 0.50 1</ambient><background>0.62 0.76 0.92 1</background><shadows>true</shadows>
      <grid>false</grid></scene>
    <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 20 0 0 0</pose>
      <diffuse>1.0 0.96 0.88 1</diffuse><specular>0.3 0.3 0.3 1</specular><direction>-0.35 0.3 -0.88</direction>
      <intensity>1.0</intensity></light>
    <light type="directional" name="sky_fill"><cast_shadows>false</cast_shadows><pose>0 0 20 0 0 0</pose>
      <diffuse>0.25 0.28 0.33 1</diffuse><specular>0 0 0 1</specular><direction>0.4 -0.3 -0.6</direction></light>
    <model name="ground"><static>true</static><link name="link">
      <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
      <visual name="visual"><pose>0 0 -0.003 0 0 0</pose><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
        {soil}</visual>
{ground_tiles}    </link></model>
"""


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--seed", type=int, default=3)
    ap.add_argument("--x0", type=float, default=1.0, help="bed start (m)")
    ap.add_argument("--length", type=float, default=4.4, help="bed length (m)")
    ap.add_argument("--bed-y", type=float, default=0.62, help="bed centre |y| (m)")
    ap.add_argument("--bed-width", type=float, default=0.30)
    ap.add_argument("--bed-height", type=float, default=0.08)
    ap.add_argument("--plant-spacing", type=float, default=0.40)
    ap.add_argument("--per-row", type=int, default=7, help="capsicums per row")
    ap.add_argument("--occluded", type=float, default=0.35, help="share of capsicums half-covered by a leaf")
    ap.add_argument("--row-planes-out", default=str(PKG.parent / "agrobot_vegetable_scanner" / "config" / "row_planes_sim.yaml"),
                    help="where the legacy row planes of the default world go (the scanner's sim input)")
    ap.add_argument("--name", default="agricultural_row",
                    help="world name; other names write worlds/<name>.sdf, <name>_ground_truth.yaml, <name>_gt_geometry.yaml")
    ap.add_argument("--fruit-depth", type=float, default=0.0,
                    help="capsicums sit 0..this m inside the canopy instead of on its lane face (no plane fits them)")
    ap.add_argument("--fruit-z", type=float, nargs=2, default=None, metavar=("LO", "HI"),
                    help="capsicum height above the bed (default 0.10 .. plant height - 0.06)")
    ap.add_argument("--plant-h", type=float, nargs=2, default=(0.30, 0.42), metavar=("LO", "HI"))
    ap.add_argument("--wobble", type=float, default=0.0, help="plants (and their fruit) jitter sideways by up to this (m)")
    ap.add_argument("--skew", type=float, default=0.0, help="the left row is angled by this (deg) against the lane")
    a = ap.parse_args()
    rnd = random.Random(a.seed)
    # the textures are shared by every generated world: always the same (seed 3), whatever this world's seed
    write_textures(PKG / "models" / "agro_textures", np.random.default_rng(3))

    face_y = a.bed_y - a.bed_width / 2 + 0.03          # capsicum centres: just inside the bed's lane edge
    soil_mat = pbr((0.36, 0.33, 0.30), 0.95, "soil.jpg", 0.02)
    new_opts = ("name", "fruit_depth", "fruit_z", "plant_h", "wobble", "skew", "row_planes_out")      # shown only when not default
    shown = {k: v for k, v in vars(a).items() if k not in new_opts or v != ap.get_default(k)}
    out = [HEADER.format(name=a.name, args=" ".join(f"{k}={v}" for k, v in sorted(shown.items())),
                         soil=pbr((0.24, 0.22, 0.20), 0.95, spec=0.02), ground_tiles=ground_tiles(soil_mat))]
    bed_mat = pbr((0.32, 0.29, 0.26), 0.95, "bed_soil.jpg", 0.02)
    xs = [a.x0 + 0.2 + i * a.plant_spacing for i in range(int((a.length - 0.4) / a.plant_spacing) + 1)]
    gt = []
    skew = math.radians(a.skew)
    for side, row in ((1, "left"), (-1, "right")):
        y_bed = side * a.bed_y
        tilt = skew if side == 1 else 0.0              # --skew: the left row angled against the lane
        off = lambda x, t=tilt: math.tan(t) * (x - a.x0)            # noqa: E731  lateral offset along the row
        out.append(bed(f"bed_{row}", a.x0 + a.length / 2, y_bed + off(a.x0 + a.length / 2), a.bed_height / 2,
                       a.length / math.cos(tilt), a.bed_width, a.bed_height, bed_mat, yaw=tilt))
        fruit_plants = sorted(rnd.sample(range(len(xs)), a.per_row))
        for i, x in enumerate(xs):
            x += rnd.uniform(-0.03, 0.03)
            h = rnd.uniform(*a.plant_h)
            dy = rnd.uniform(-a.wobble, a.wobble) if a.wobble > 0 else 0.0     # (no extra draws: same default world)
            occ = None
            if i in fruit_plants:
                vid = len(gt) + 1
                fx = x + rnd.uniform(-0.04, 0.04)
                lo, hi = a.fruit_z if a.fruit_z else (0.10, h - 0.06)
                fz = a.bed_height + rnd.uniform(lo, min(hi, h - 0.06))
                colour = rnd.choice(list(COLOURS))
                occluded = rnd.random() < a.occluded
                depth = rnd.uniform(0.0, a.fruit_depth) if a.fruit_depth > 0 else 0.0
                fy = side * (face_y + depth) + off(fx) + dy                    # deeper = away from the lane
                gt.append({"id": vid, "row": row, "colour": colour, "maturity": COLOURS[colour][1],
                           "occluded": occluded, "x": round(fx, 4), "y": round(fy, 4), "z": round(fz, 4)})
                out.append(capsicum(f"capsicum_{vid:02d}", fx, fy, fz, colour))
                occ = (fx, fy, fz) if occluded else None
            out.append(plant(f"plant_{row}_{i:02d}", x, y_bed + off(x) + dy, side, rnd, h, occ))

    # fence + asymmetric landmarks: structure for the lidar (the plants are mostly below/around its plane)
    xa, xb, half = -1.5, a.x0 + a.length + 1.8, 2.0
    wood = pbr((0.42, 0.42, 0.40), 0.85)   # weathered grey: not capsicum-coloured
    out += [box("fence_n", (xa + xb) / 2, half, 0.3, xb - xa, 0.08, 0.6, wood),
            box("fence_s", (xa + xb) / 2, -half, 0.3, xb - xa, 0.08, 0.6, wood),
            box("fence_w", xa, 0, 0.3, 0.08, 2 * half, 0.6, wood),
            box("fence_e", xb, 0, 0.3, 0.08, 2 * half, 0.6, wood),
            box("crate_a", -0.9, 1.45, 0.2, 0.5, 0.35, 0.4, pbr((0.35, 0.38, 0.42), 0.7), yaw=0.3),
            box("crate_b", xb - 0.6, -1.4, 0.25, 0.4, 0.6, 0.5, pbr((0.3, 0.32, 0.6), 0.6), yaw=-0.2),
            cylinder("tank", xb - 0.7, 1.35, 0.4, 0.3, 0.8, pbr((0.25, 0.45, 0.7), 0.4))]
    out.append("  </world>\n</sdf>\n")
    default = a.name == "agricultural_row"
    pre = "" if default else f"{a.name}_"                                   # default keeps today's file names
    world = PKG / "worlds" / f"{a.name}.sdf"
    world.parent.mkdir(exist_ok=True)
    world.write_text("".join(out))

    (PKG / "worlds" / f"{pre}ground_truth.yaml").write_text(
        "# GENERATED by scripts/generate_row_world.py together with agricultural_row.sdf. Map frame = world frame.\n"
        + yaml.safe_dump({"seed": a.seed, "vegetables": gt}, sort_keys=False))
    # every solid of the world for the 3D-map evaluation (agrobot_vegetable_scanner/evaluate_map.py); the soil is a thin slab
    _gt("box", (xa + xb) / 2, 0.0, -0.01, (0, 0, 0), (xb - xa + 2.0, 2 * half + 2.0, 0.02), "ground")
    (PKG / "worlds" / f"{pre}gt_geometry.yaml").write_text(
        "# GENERATED by scripts/generate_row_world.py: the solids of agricultural_row.sdf in world (= map) coordinates.\n"
        "# kind box: size = (sx, sy, sz); cylinder: (radius, length), axis z; ellipsoid: radii (rx, ry, rz).\n"
        "# pose rpy is the SDF convention R = Rz(yaw) Ry(pitch) Rx(roll).\n"
        + yaml.safe_dump({"seed": a.seed, "solids": GT}, sort_keys=False, default_flow_style=None))
    planes = {"visual_height": 0.5, "planes": {
        # legacy planes "as measured": through the real lane face of each bed (the left one follows --skew)
        "left_row": {"point": [0.0, face_y - math.tan(skew) * a.x0, 0.0], "normal": [math.sin(skew), -math.cos(skew), 0.0],
                     "x_range": [a.x0 - 0.2, a.x0 + a.length + 0.2], "z_range": [0.0, 0.7]},
        "right_row": {"point": [0.0, -face_y, 0.0], "normal": [0.0, 1.0, 0.0],
                      "x_range": [a.x0 - 0.2, a.x0 + a.length + 0.2], "z_range": [0.0, 0.7]}}}
    if default:                     # the other worlds' planes were never used by anything
        Path(a.row_planes_out).write_text(
            "# GENERATED by agrobot_gazebo/scripts/generate_row_world.py: vertical planes through the capsicum faces "
            "of the sim rows.\n" + yaml.safe_dump(planes, sort_keys=False))

    # occupancy map (map frame = world frame): beds + fence + landmarks as obstacles
    res, ox, oy = 0.05, xa - 0.5, -half - 0.5
    w, h = int((xb + 0.5 - ox) / res), int((half + 0.5 - oy) / res)
    grid = np.full((h, w), 254, np.uint8)

    def fill(cx, cy, sx, sy):
        i0, i1 = int((cx - sx / 2 - ox) / res), int(math.ceil((cx + sx / 2 - ox) / res))
        j0, j1 = int((cy - sy / 2 - oy) / res), int(math.ceil((cy + sy / 2 - oy) / res))
        grid[max(0, h - j1):max(0, h - j0), max(0, i0):max(0, i1)] = 0

    for side in (1, -1):
        t = skew if side == 1 else 0.0                 # the left bed is tilted by --skew (as in the world)
        if t == 0.0:
            fill(a.x0 + a.length / 2, side * a.bed_y, a.length, a.bed_width)
            continue
        cx, cy = a.x0 + a.length / 2, side * a.bed_y + math.tan(t) * a.length / 2
        hl, hw = a.length / math.cos(t) / 2, a.bed_width / 2
        corners = [(cx + sx * hl * math.cos(t) - sy * hw * math.sin(t), cy + sx * hl * math.sin(t) + sy * hw * math.cos(t))
                   for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        img = Image.fromarray(grid)
        ImageDraw.Draw(img).polygon([((x - ox) / res, h - (y - oy) / res) for x, y in corners], fill=0)
        grid[:] = np.asarray(img)
    for cx, cy, sx, sy in ((( xa + xb) / 2, half, xb - xa, 0.08), ((xa + xb) / 2, -half, xb - xa, 0.08),
                           (xa, 0, 0.08, 2 * half), (xb, 0, 0.08, 2 * half), (-0.9, 1.45, 0.5, 0.5),
                           (xb - 0.6, -1.4, 0.6, 0.6), (xb - 0.7, 1.35, 0.6, 0.6)):
        fill(cx, cy, sx, sy)
    maps = PKG / "worlds"
    Image.fromarray(grid).save(maps / f"{a.name}_map.pgm")
    (maps / f"{a.name}_map.yaml").write_text(
        f"image: {a.name}_map.pgm\nmode: trinary\nresolution: {res}\norigin: [{ox:.3f}, {oy:.3f}, 0.0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
    n_occ = sum(v["occluded"] for v in gt)
    print(f"wrote {world.name}: {len(gt)} capsicums ({n_occ} half-occluded), beds x {a.x0}..{a.x0 + a.length}, "
          f"row planes |y| = {face_y:.3f}; map {w}x{h} -> {maps}")


if __name__ == "__main__":
    main()
