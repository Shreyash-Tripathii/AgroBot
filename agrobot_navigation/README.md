# agrobot_navigation

Everything that moves the robot on a map: SLAM mapping, localization, Nav2 (planner, controller, smoother, behaviors), the
autonomous frontier explorer, the saved maps, and the **EMRA** components written for this project (a Nav2 local
controller, a map localizer that replaces AMCL, a path smoother). It also holds the trial scripts of the EMRA paper
experiments and the instructions for the **3D voxel map** (second half of this file).

Runs on: the **telemetry RPi** (Nav2 + SLAM / localization, started by `autonomy_manager`), the **PC** (simulation, voxel-map building).

## Quick start

Normally you press a button in Foxglove (`autonomy_manager`: Explore / Mapping / Localization / Stop). By hand:

```bash
ros2 launch agrobot_navigation autonomy.launch.py mode:=mapping [record:=true]    # SLAM; Ctrl-C saves maps/<name>.yaml/.pgm
ros2 launch agrobot_navigation autonomy.launch.py explore:=true                   # SLAM + Nav2 + frontier explorer, saves and exits
ros2 launch agrobot_navigation autonomy.launch.py mode:=localization [map_name:=X] [voxel:=true]
ros2 launch agrobot_navigation autonomy.launch.py stack:=emra mode:=localization  # EMRA stack (= autonomy_emra.launch.py)
ros2 launch agrobot_navigation autonomy.launch.py mode:=localization sim:=true    # with the Gazebo sim
```

| Argument | Meaning |
|---|---|
| `mode` | `mapping` (SLAM Toolbox + `map_autosaver`) or `localization` (default: map server + localizer + Nav2) |
| `explore` | `true`: mapping + Nav2 + `frontier_explorer`; saves the map and exits when no frontier is left |
| `stack` | `default`: AMCL + `global_localizer` spin + DWB (`nav2_params.yaml`). `emra`: EMRA localizer + EMRA controller + EMRA smoother, all parameters in `nav2_params_emra.yaml` (`autonomy_emra.launch.py` is this with `stack:=emra` as default) |
| `controller` | `dwb` or `emra`; empty = the stack's own. `emra` on the default stack swaps in the EMRA controller only |
| `map_name` | name to save (mapping) / load (localization); empty = auto-named / latest (`maps/latest_map.txt`) |
| `global_localize`, `initial_pose:=x,y,yaw` | default stack: run the `global_localizer` spin or give AMCL a fixed start pose (sim trials); EMRA stack: `initial_pose` skips the global search |
| `record` | mapping: also record the 3D survey (camera, TF, joints, scan, odom) into `maps/<name>_3d/`, push it to the PC when mapping stops |
| `sweep` | mapping: arm holds the camera still facing the row (`auto` = with `record:=true`) |
| `loop_closure` | mapping: `false` = slam_toolbox without loop closing (no `map -> odom` jumps) |
| `voxel`, `voxel_map` | localization: load `<map>_3d/voxels.npz` (or the given directory) as a costmap layer + MoveIt boxes |
| `sim`, `use_sim_time` | Gazebo: sim clock, maps in `maps/sim/`, faster limits from `sim_speed_overrides.yaml` |

Speed limits of the EMRA stack on the real robot: at most 0.2 m/s (`FollowPath.max_vel_x`, `velocity_smoother`), at least 0.1 m/s
when driving forward (`FollowPath.min_drive_speed`: the wheels stall and slip below that); a scanner pause (`/speed_limit` < 1 cm/s)
is a full stop. The robot footprint is the chassis polygon plus 5 cm per side in both costmaps (`[[0.1725, 0.1525], ...]`).

## Package layout

```
agrobot_navigation/
├── launch/         autonomy.launch.py  autonomy_emra.launch.py
├── config/         nav2_params.yaml  nav2_params_emra.yaml  slam_toolbox_params.yaml  sim_speed_overrides.yaml  survey_record_qos.yaml
├── behavior_trees/ navigate_to_pose_emra.xml
├── maps/           saved maps (+ sim/)  and the 3D surveys <map>_3d/
├── scripts/        frontier_explorer.py  global_localizer.py  map_autosaver.py   emra/ (trial runners, tasks/t0..t8)
├── agrobot_navigation/   __init__.py  maps.py  paths.py   (Python module)
├── src/ include/ bench/ test/ plugins/                    (EMRA C++: emra_controller, emra_localization, emra_smoother)
├── docs/           emra_controller.md  emra_localization.md
├── CMakeLists.txt  package.xml
```

## File reference

### `launch/`

| File | What it does |
|---|---|
| `autonomy.launch.py` | The master launch (arguments above). Mapping: SLAM Toolbox + `map_autosaver` (+ recording, + arm sweep, + `survey_push.sh` on shutdown); `explore`: also Nav2 and the frontier explorer; localization: `map_server` + localizer (`amcl` + `global_localizer`, or `emra_localizer`) + Nav2 (controller, smoother, planner, behaviors, BT navigator, velocity smoother, waypoint follower) + the optional voxel layer. |
| `autonomy_emra.launch.py` | A few lines: loads `autonomy.launch.py` with `stack` defaulting to `emra`. Kept so `autonomy_manager` and scripts keep their command. |

### `config/`

| File | What it is |
|---|---|
| `nav2_params.yaml` | Default stack: `amcl`, `bt_navigator`, `controller_server` (DWB), both costmaps (with the `sonar_layer` from the bumper ultrasonics), `map_server`, `map_saver`, `planner_server`, `smoother_server`, `behavior_server`, `waypoint_follower`, `velocity_smoother`. |
| `nav2_params_emra.yaml` | The whole EMRA stack in one file: the same Nav2 sections plus the EMRA controller (`FollowPath`, e.g. `max_vel_x`, `min_drive_speed`, `stall_time_s`, dynamic-obstacle prediction), `EmraSmoother` and the `emra_localizer` section. Keep the shared parts in sync with `nav2_params.yaml`. |
| `sim_speed_overrides.yaml` | Applied last in the simulation: 0.5 m/s, 1.5 rad/s, `min_drive_speed: 0`. |
| `slam_toolbox_params.yaml` | slam_toolbox (async online mapping) parameters. |
| `survey_record_qos.yaml` | QoS override for `ros2 bag record` of a survey, so `/tf` publishers of both durabilities are recorded. |

### `behavior_trees/`

| File | What it is |
|---|---|
| `navigate_to_pose_emra.xml` | Nav2's default navigate-to-pose-with-replanning tree plus one change: the path is smoothed by the EMRA smoother after every `ComputePathToPose`. |

### `maps/`

| File | What it is |
|---|---|
| `map_20261128_230036.{pgm,yaml}`, `map_20261128_230950.{pgm,yaml}` | The two arenas of the paper (Env A and Env B). |
| `latest_map.txt` | Name of the map localization loads when `map_name` is empty (rewritten by `map_autosaver`). |
| `sim/agro_maze.{pgm,yaml}`, `sim/sim_field.{pgm,yaml}` | Simulation maps of the maze world (exact, generated) and of the default crop field; `sim/latest_map.txt` is the simulation's pointer. New runs write `map_<time>.*` and `<map>_3d/` here (git-ignored, as are real surveys). |

### `scripts/`

| File | What it does |
|---|---|
| `frontier_explorer.py` | Autonomous exploration: finds frontier clusters (free cells beside unknown space, with clearance) in `/map`, sends `NavigateToPose` goals, blacklists unreachable ones; when none are left it calls `/save_map_now` and exits 0. |
| `global_localizer.py` | Default stack only: AMCL start-up state machine SCATTER -> SPIN -> MONITOR -> LOCALIZED (or FAILED): re-scatters the particles, spins slowly in place, waits for convergence, clears both costmaps. |
| `map_autosaver.py` | Caches the latest `/map` and writes the Nav2 `.pgm` + `.yaml` and `latest_map.txt` when `/save_map_now` is called or on Ctrl-C. |

### `scripts/emra/` - trial runners (EMRA paper experiments, not needed to drive the robot)

| File | What it does |
|---|---|
| `run_trials.py` | `NavigateToPose` trials against a running Gazebo + Nav2 stack (DWB vs EMRA): teleports to the start, sends the goal, writes `trials.csv`, tracks and per-cycle controller stats; resumable. |
| `analyze_trials.py` | Summarises a run folder: success rate, time, path length, clearance, command rate, EMRA timing; writes `summary_by_goal.csv`. |
| `tracking_eval.py` | How well the controller follows the plan (cross-track error against the plan at least 1 s old) in the maze world. |
| `loc_eval.py` | Localization against Gazebo ground truth: time to fix, then goals driven with the pose error recorded at 20 Hz. |
| `tasks/lib.sh` | Shared settings of the task scripts (paths, results folder `<workspace>/data/emra_results`, world, process cleanup that always matches full paths). |
| `tasks/t0_pc_setup.sh`, `t0_rpi2_chrony.sh` | One-time set-up of the hardware-in-the-loop (HIL) network: PC as time server and as the "hardware Pi" at 192.168.50.11; chrony poll on the telemetry RPi. |
| `tasks/t1_link_check.sh` | `up` / `down` / `status` of the HIL Ethernet link (ping, clock offset, ROS discovery). |
| `tasks/t2_bench.sh` | Timing benchmark of the controller core (`emra_ctrl_bench`) on the PC and the RPi. |
| `tasks/t3_sim_trials.sh` | DWB vs EMRA on the maze in Gazebo (PC only). |
| `tasks/t4_hil_trials.sh` | Hardware-in-the-loop: Gazebo on the PC, Nav2 on the RPi, controller CPU measured on the Pi. |
| `tasks/t5_real_trial.sh` | One real-robot trial (run on the RPi; someone at the e-stop). |
| `tasks/t6_loc_offline.sh` | Offline benchmark of the localizer core (`emra_loc_bench`). |
| `tasks/t7_loc_sim.sh` | Localizer vs AMCL in Gazebo against ground truth. |
| `tasks/t8_loc_shadow.sh` | Shadow test on the real robot: the EMRA localizer runs next to AMCL without publishing TF; both poses are compared. |

### `agrobot_navigation/` (Python module)

| File | What it is |
|---|---|
| `maps.py` | Where the maps live: `maps/` of this package in the **source** tree (so saved maps survive a rebuild), `share/.../maps` otherwise; `resolve_maps_directory`, `maps_dirs`, `resolve_latest_map_yaml`. Used by `autonomy.launch.py` and by the survey tools of `agrobot_vegetable_scanner`. |
| `paths.py` | `workspace_root()` (`$AGROBOT_WS`, else the install prefix's workspace) and `data_dir(*parts)` = `<ws>/data/<parts>` where everything generated goes (creates `data/COLCON_IGNORE`). |
| `__init__.py` | Empty (marks the package). |

### C++: the EMRA components (`src/`, `include/`, `bench/`, `test/`, `plugins/`)

Each has a ROS-free **core** (unit-tested, benchmarked without ROS) and a thin ROS wrapper. Algorithm and tuning details:
`docs/emra_controller.md` and `docs/emra_localization.md`.

| Component | Files | What it does |
|---|---|---|
| **EMRA local controller** (Nav2 `nav2_core::Controller` plugin `agrobot_emra_controller::EmraController`) | `src/emra_controller/{controller_core,local_grid,emra_controller}.cpp`, `include/agrobot_emra_controller/{emra,controller_core,local_grid,dynamic_tracker,scenarios,emra_controller}.hpp` | 20 Hz receding-horizon trajectory optimiser: K knots of (v, w) over the horizon, rolled out with a unicycle model and scored on the local costmap and the global plan with the Enhanced Mud Ring Algorithm (`emra.hpp`, from the paper). `local_grid.hpp` = costmap window + distance fields; `dynamic_tracker.hpp` = moving-obstacle prediction from the lidar; `scenarios.hpp` = synthetic worlds shared by tests and benchmark; `emra_controller.cpp` = the plugin (also applies `min_drive_speed`, the pause-as-full-stop and the stall check). Publishes `/emra_trajectory`, `/emra_stats`, `/emra_moving_obstacles`. |
| **EMRA localizer** (node `emra_localizer`, replaces AMCL + the spin) | `src/emra_localization/{localization_core,emra_localizer_node}.cpp`, `include/agrobot_emra_localization/{localization_core,map_io}.hpp` | Global pose from one 360-degree scan and scan-matching tracking with an odometry prior, both optimised with EMRA over a likelihood field of the map; detects loss / kidnapping. Publishes `map -> odom`, `/emra_localizer/{state,status,candidates}` (state e.g. `LOCALIZED`). `map_io.hpp` = ROS-free PGM / map_server loading for tests. |
| **EMRA smoother** (Nav2 `nav2_core::Smoother` plugin `agrobot_emra_smoother::EmraSmoother`) | `src/emra_smoother/{bspline,emra_optimizer,grid_map_view,path_problem,path_validator,smooth_core,emra_smoother}.cpp`, `include/agrobot_emra_smoother/*.hpp` | Re-shapes the global path with a cubic B-spline whose control points EMRA optimises (length, bending energy, curvature, Voronoi-field and clearance cost); only candidates that pass the exact footprint validator are returned, otherwise the input path. Publishes `/plan_smoothed`, `/emra_smoother/stats`. |
| `plugins/emra_controller_plugin.xml`, `plugins/emra_smoother_plugin.xml` | pluginlib registration of the two Nav2 plugins (`libagrobot_emra_controller_plugin.so`, `libagrobot_emra_smoother_plugin.so`). |
| `bench/emra_ctrl_bench.cpp`, `bench/emra_loc_bench.cpp` | Offline benchmarks without ROS: controller cycle time and closed-loop behaviour on synthetic worlds (`--budget-ms --pop --repeats --out`); localizer on the real Pi room scan, synthetic maps and drifting odometry (`--data --trials --out`). |
| `test/emra_controller/test_emra_controller.cpp` (+ `data/pi_room_blobs_local_costmap.bin`) | 21 gtests: the optimiser (sphere, determinism, Deb rules, time budget), distance fields, closed-loop scenarios (box, tight bend, stale plan, chicane, 20 Hz budget, real-room costmap, escape), the minimum-drive-speed rule. |
| `test/emra_localization/test_localization.cpp` (+ `data/room_map.pgm`, `data/room_scan.txt`) | 10 gtests: real room scan, symmetric rooms (ambiguity), tracking with drifting odometry, loss detection, scan de-skew. |
| `test/emra_smoother/test_emra_smoother.cpp` | 2 gtests: a smooth valid path, never an invalid replacement. |

Run the tests: `colcon test --packages-select agrobot_navigation` (3 executables, 33 test cases).

### `docs/`, build files

| File | What it is |
|---|---|
| `docs/emra_controller.md` | EMRA controller: algorithm, parameters, tracking results, benchmark, the maze test world, the task scripts. |
| `docs/emra_localization.md` | EMRA localizer: how it works, measured results, tests and tools. |
| `CMakeLists.txt`, `package.xml` | Builds both plugins, the node, benchmarks and tests; installs launch / config / maps / behavior trees, the scripts and the Python module. |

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
   It takes the newest survey in `~/ros2_ws/data/surveys` (by the date in its name), builds the map and copies `voxels.npz`,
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
`agrobot_gazebo/worlds/gt_geometry.yaml` (`evaluate_map.py`): with the poses the robot has (EMRA) the map's median error is 1.5 cm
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
