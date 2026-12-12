# agrobot_navigation

`autonomy.launch.py` / `autonomy_emra.launch.py` start SLAM (mapping) or localization + Nav2 (see the modes table in the
repo `CLAUDE.md`); `config/` holds the Nav2 / SLAM parameters (`nav2_params_emra.yaml` is the EMRA stack), `maps/` the
saved maps. Normally you start them with the Foxglove buttons (`autonomy_manager`).

# 3D voxel map of the field

A mapping run records the camera next to the 2D map; the PC turns the recording into a 3D voxel map; localization
loads it as a costmap layer (and the crop scanner uses it to locate fruit, see `agrobot_vegetable_scanner/README.md`).

```
mapping run (slam_toolbox, record:=true, camera still) ──► survey_push.sh ──► PC: process_survey.py ──► voxels.npz
   camera, TF, scan, odom recorded beside the map            (robot -> PC)      (stereo + lidar,          back on the robot
                                                                                 re-localised)
```

## Steps
1. **Map the field with recording** (Foxglove "Mapping"; with the default `TELEMETRY_ARGS` `autonomy_args:="record:=true voxel:=true"`
   it records, or by hand):
   ```bash
   ros2 launch agrobot_navigation autonomy_emra.launch.py mode:=mapping record:=true     # teleop slowly along the rows
   ```
   With `record:=true` the arm turns toward the rows and holds still there (`sweep:=auto`; `sweep:=false` turns it off):
   the hobby servos lag their reported angle, which ruins the stereo when they move. The camera is tilted ~9 deg down so
   the lidar plane (16.5 cm high) is in the picture from 0.4 m away; the builder fuses the lidar returns each frame sees
   with the stereo depth. Stopping mapping saves `maps/<map>.yaml/.pgm` and `maps/<map>_3d/` (bag, params);
   `survey_push.sh` copies both to the PC (`AGROBOT_PC=user@pc` in `/etc/default/agrobot`; log `<map>_3d/push.log`) and,
   once that succeeded, deletes the recording (`<map>_3d/bag`) on the robot; the maps stay.
2. **On the PC** (about 12 min per 5 min of driving):
   ```bash
   source ~/ros2_ws/install/setup.bash && ros2 run agrobot_vegetable_scanner process_survey.py
   ```
   It takes the newest survey in `~/ros2_ws/surveys` (by the date in its name), builds the map and copies `voxels.npz`,
   `cloud.ply`, `build_report.json` back to the robot's `maps/<map>_3d/`.
3. **Use it**: Foxglove "Localization" (or `autonomy_emra.launch.py voxel:=true`). `/voxel_map/cloud` shows in Foxglove /
   RViz, `voxel_map_server` feeds Nav2 (`/voxel_obstacles`: occupied voxels 6-22 cm high, the base's height, so canopy
   overhanging the lane does not block it) and MoveIt (collision boxes near the arm). If the map has no voxels a red
   `NO VOXEL LAYER FOUND` banner shows and localization runs without them.

One-time setup: the survey push needs the telemetry RPi's ssh key on the PC (`ssh-copy-id`) and `openssh-server` there.
The map is a snapshot: plants grow, so re-survey to refresh it.

## Calibrating the camera (once per camera; needed for 3D mapping)
The stereo assumes a calibrated pinhole camera; keyframes are undistorted with the recorded `camera_info` (K, D).
1. Print a checkerboard, glue it flat on a rigid board, measure the squares. `--size` is the INNER corners (a board of
   7 x 9 squares has 6 x 8), `--square` the square side in metres.
2. On the PC: `sudo apt install ros-jazzy-camera-calibration`.
3. With the PC link running, on the PC (domain 77), republish the stream as raw and start the calibrator:
   ```bash
   ros2 run image_transport republish --ros-args -p in_transport:=compressed -p out_transport:=raw -p qos_overrides./camera/image_raw/compressed.subscription.reliability:=best_effort -r in/compressed:=/camera/image_raw/compressed -r out:=/camera/image_raw
   ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 --no-service-check --fix-aspect-ratio --zero-tangent-dist -k 2 --ros-args -r image:=/camera/image_raw
   ```
   (Jazzy ignores the old positional `compressed raw`; the stream is best effort, hence the override. The camera node
   has no `set_camera_info` service, hence `--no-service-check`; the file is saved by hand. The other flags keep a webcam
   fit stable: square pixels, no tangential term, 2 radial terms. If it fails with "compiled using NumPy 1.x", prefix it
   with `PYTHONNOUSERSITE=1`.)
4. Move the board over the whole image (corners and edges), at 0.3-1.5 m and tilted, until X / Y / Size / Skew are
   green; Calibrate. Accept only if cx, cy are within ~15 px of the image centre (320, 180), the linearity error is
   < ~0.5 px and the reprojection error < ~0.5 px; else redo it. Save.
5. Copy `ost.yaml` from `/tmp/calibrationdata.tar.gz` to the hardware RPi (e.g.
   `~/ros2_ws/src/Agrobot/agrobot_vegetable_scanner/config/camera_c270.yaml`), put `camera_calibration:=<that path>` in
   `HARDWARE_ARGS` (`/etc/default/agrobot`) and restart the hardware service. Calibrate at the resolution the camera
   node uses (640 x 360 MJPG); redo it if that changes.
6. Check the camera mount (a mount or servo zero error moves every voxel and fruit): lay the board flat on the floor,
   its centre ~30 cm ahead of the bumper, move the arm to yaw 0, shoulder 0, wrist 0.7, measure the centre of the
   checkered area with a tape, and on the hardware RPi run
   `ros2 run agrobot_vegetable_scanner check_camera_mount.py --ahead 0.30 --left 0.0`. Within 2 cm is fine; otherwise
   it prints what to add to `camera_pitch` / `camera_yaw`.

## How the map is built (`agrobot_vegetable_scanner/voxel/`, `scripts/build_voxel_map.py`)
1. **Poses** (`bag_io.py`): every `/tf` and `/tf_static` goes into a `tf2_ros.Buffer`; the camera pose in `map` is looked
   up at each image stamp (EMRA `map→odom` × EKF `odom→base_footprint` × the arm chain from `robot_state_publisher`).
   A frame becomes a *keyframe* when the camera moved ≥ 1.5 cm (`--keyframe-spacing`) or turned ≥ 5°.
2. **Pose refinement** (`refine.py`; off with `--no-refine`): TF is not good enough for stereo on the real robot (the
   servo arm put the camera ~8° from the model: 3.3 px reprojection error, 0.2 px after). SIFT matches between
   keyframes fit one camera-on-robot correction + intrinsics, plus a small correction per keyframe. The log prints the
   camera error it found. A rotation about the direction of travel only shows when the robot also turns.
3. **Depth** (`mvs.py`, torch): for each keyframe, 4 neighbours with an 8–25 cm baseline and a similar view direction;
   96 fronto-parallel planes (uniform in inverse depth, 0.2–3 m, `--max-depth`); each neighbour is warped by the
   plane-induced homography and compared with 7×7 ZNCC; the best 2 neighbours are averaged per pixel (occlusion robust);
   **semi-global matching** smooths the cost volume, so walls and floor get a depth too; sub-plane refinement; only
   depths that agree (3 %) with at least 3 (`--agree`) of 16 neighbours' own depth maps (`--check-neighbours`) survive;
   small stray blobs are removed. About 1.2 s per keyframe on an RTX 3050. Optional `--patchmatch 3` (`patchmatch.py`)
   gives every pixel its own tilted plane: better on thin rods and angled surfaces, several times slower.
4. **Fusion** (`voxel_grid.py`): 2 cm log-odds grid; rays give free space up to the surface and an occupied voxel at it
   (once per frame); a voxel is occupied with log-odds > 0.85 **and** ≥ 2 hits, or ≥ 2 lidar hits. Nothing below
   `--floor-z` (-3 cm), and no camera voxel with fewer than 3 occupied neighbours.

**Texture matters most.** Plain walls and a painted floor have almost no texture (about 0.3 grey levels of detail against
3.7 of camera noise), so they get no depth and do not appear; textured soil, plants and rods do. A smooth-soil Gazebo world
gave 1.8 % of pixels with a depth and 2 % complete beds; the textured one gives the numbers below.

## slam_toolbox loop closures (`--poses`)
slam_toolbox publishes `map -> odom` as it is at the time. When it closes a loop it corrects the map, but the bag keeps
the old `map -> odom` for everything recorded before the closure: those frames would sit where the map used to be, and
the voxel layer would not line up with the saved map.
- `record:=true` also records `/scan` and `/odometry/filtered`; `loop_closure:=false` on the mapping launch turns loop
  closing off (no jumps, but the drift stays in the map).
- `build_voxel_map.py` reports every step in the recorded `map -> odom` of at least `--jump-cm` (3) / `--jump-deg` (0.5)
  (`map_odom_jumps` in `build_report.json`).
- `--poses relocalize` (`relocalize.py`): the bag's `/scan`, `/tf`, `/tf_static`, `/odometry/filtered` are played back
  (sim time, 1x, `--relocalize-rate`) into `map_server` with the **saved final map** and the EMRA localizer (the survey's
  own `params/nav2_params_emra.yaml`), started at the recorded pose of the first scan. Its poses replace the recorded
  `map -> odom`; saved as `relocalized_poses.csv` and reused next time (`--redo-relocalize`). It runs in a private ROS
  domain restricted to localhost: a running simulation or robot is not touched.
- `--poses auto` (default) = `relocalize` when a jump was found, else `tf`. If the re-localisation fails (an old bag
  without `/scan`) it falls back to `tf` with a warning; `voxel:=true` then warns that the layer may be misaligned.

## Quality
Gazebo `agricultural_row`, one lane up and back, 2 cm voxels, ~2 min on an RTX 3050, scored against
`worlds/gt_geometry.yaml` (`evaluate_map.py`): with the poses the robot has (EMRA) the map's median error is 1.5 cm
(90 % of voxels within 5 cm of a true surface); completeness within 5 cm is 82 % for beds, 88 % stems, 79 % capsicums,
72 % leaves (with true poses: 97 / 97 / 87 / 81 %). The slam loop-closure test: base pose against the simulator's truth,
mean error 3.2 cm recorded vs 2.7 cm re-localised (max 12.3 vs 5.0 cm); longer runs with more drift gain more.
On the real robot (office, 333 keyframes) the map held 47 k voxels with 0 false obstacles on the driven path; it keeps
97 % of the wall surface the camera ever saw. The arm servos are open loop (their joint states are an estimate), so
arm-pose error goes straight into the depth: keep the camera still while mapping.

Consumers (Gazebo, EMRA stack, 2.6 m up the lane): lethal cells at the lane-facing bed faces in the local costmap rise
from 30 to 158 (the lidar cannot see the 8 cm beds); the global costmap is unchanged; the MoveIt planning scene gets 188
boxes within 0.6 m of the robot. The arm only reaches ~0.3 m, so in the real rows (bed faces 0.47 m from the lane centre)
the boxes matter when the robot drives closer to the rows or for leaves that overhang the lane.
