# agrobot_vegetable_scanner

Crop scanner for AgroBot. The arm camera sweeps the crop row, visually servos onto uncertain detections, locates every
vegetable in the `map` frame by ray-casting into the **3D voxel map of the field** and keeps a de-duplicated SQLite
registry. The detector model runs on the PC over the **PC link**. Building the voxel map (mapping run, survey push,
`process_survey.py`, camera calibration, loop closures) is documented in `agrobot_navigation/README.md`; the builder
code is in `agrobot_vegetable_scanner/voxel/`.

```
camera_node (hardware RPi) ──PC link──► detector (PC) ──PC link──► canopy_scanner + crop_registry
                                                                    rays x voxel map -> fruit positions -> SQLite
```

## Run a scan on the real robot
Prerequisite: the field was mapped with recording and `process_survey.py` has put `voxels.npz` beside the map (see the
navigation README). Then:

1. **Foxglove**: press **Localization** (robot at the start of the row, facing along it; press Stop first if another
   mode runs).
2. **PC, terminal 1**: the detector (domain 77, over the PC link). The large model lives outside the repo:
   ```bash
   source ~/ros2_ws/src/AgroBot/agrobot_bringup/config/dds/pc_link_env.sh && ros2 launch agrobot_vegetable_scanner detector.launch.py image_topic:=/camera/image_raw/compressed model:=$HOME/ros2_ws/data/models/yoloe-26l/yoloe-26l-seg.pt
   ```
   (`model:=<onnx>` for a small model; YOLOE `.pt` files need their `mobileclip*.ts` beside them.)
3. **PC, terminal 2**: the scan, split over both RPis (the whole scan on the telemetry RPi saturates it next to Nav2):
   ```bash
   ~/ros2_ws/src/AgroBot/agrobot_vegetable_scanner/scripts/row_scan_split.sh 2.0      # row length in metres
   ```
   Scanner, registry and mission run on the hardware RPi, moveit_servo on the telemetry RPi; the current 3D map is copied
   over first; Ctrl-C stops both. The single-machine launch is `ros2 launch agrobot_vegetable_scanner row_scan.launch.py
   row_length:=5.0` (simulation, faster computers).
4. **Result**: the count is printed at the end; the data stays on the hardware RPi in
   `~/ros2_ws/data/crop_registry/row_<time>/` (`crop_registry.db` + `images/`). Copy it to the PC:
   `scp -r rpi@agro.local:ros2_ws/data/crop_registry/row_<time> ~/crop_scan`.

`row_scan.launch.py` starts moveit_servo, the canopy scanner (switched on only once the checks pass) and the crop
registry, and runs `row_scan_mission.py`:
1. **Checks** (refuses to move and exits otherwise): `/autonomy_manager/mode` is `localization`, slam_toolbox is not
   running, the localizer and `bt_navigator` are active, `map -> base_footprint` exists, the detector publishes
   `/vegetable_maturity/detections`, and the voxel map exists (red banner otherwise).
2. **Drives** `row_length` m straight ahead of where the robot stands, turns round and drives back: with
   `scan_side:=left` it scans the row on its left going out and the other row coming back. The scanner sweeps, stops the
   base while it centres on a fruit, and the registry fills the database. `speed:=` sets Nav2's limit for the drive and
   restores it afterwards (0 = keep Nav2's, normally 0.1-0.2 m/s on the EMRA stack).
3. **Counts** the vegetables registered during the run and exits:
   ```
   ROW SCAN COMPLETE: 5 vegetable(s) counted (confirmed)
     + 2 unconfirmed candidate(s) (seen < 3 times), 7 registered in all; 4 flagged for review (...)
   ```
   Trust the confirmed count: a candidate seen once or twice is often a partial second view of a fruit already counted.
   Each run gets its own database folder unless `data_dir:=` points at an existing one.

Database `<data_dir>/crop_registry.db`, table `vegetables`: `id, veg_type, maturity, confidence, map_x, map_y, map_z,
obs_count, confirmed, image_path, last_seen, needs_review`; snapshots in `<data_dir>/images/`.

## How a fruit is located (`voxel/raycast.py`, `geometry.Locator`)
5 rays through the detection box (centre + 4 points in its inner half) are cast into the voxel map. The box width gives
a monocular distance estimate (`fruit_size` 7 cm: d = fx * 0.07 / width); each ray takes the **first** surface it crosses
within [d/2, 1.5 d] of that estimate (a ray that misses a fruit absent from the map would otherwise land on
the stem / bed / soil behind it). The fruit centre is the median of those distances + `fruit_radius` (3.5 cm) along the
centre ray. When no ray finds a fitting surface the size estimate alone places it (`size_fallback`; registry stat
`size_only`). Legacy: without `voxel_map` the row planes (`row_planes`) are used.

## PC link (camera to the PC, detections back)
The hardware RPi's boot service publishes the arm webcam (`camera_node.py`: newest frame only, JPEG at `camera_fps`, best
effort, capture-time stamps) and runs `agrobot_bringup/launch/pc_link.launch.py`: `domain_bridge` forwards only
`/camera/image_raw/compressed` + `camera_info` to the PC's ROS domain (`pc_domain`, 77) and the detections (+ the frames
they were made on) back. The robot's own DDS stays Ethernet-only. Set up once: `sudo apt install ros-jazzy-domain-bridge`
on the hardware RPi and the PC, then write the DDS files with `agrobot_bringup/service/setup_dds.sh` (hardware RPi: robot domain on
Ethernet + domain 77 over Wi-Fi with the PC as peer; PC: domain 77 only). In every PC terminal that talks to the robot,
`source agrobot_bringup/config/dds/pc_link_env.sh` (sets `CYCLONEDDS_URI` and `ROS_DOMAIN_ID=77`). Full steps: `SETUP.md`.

## Package layout

```
agrobot_vegetable_scanner/
├── launch/    scanner  detector  row_scan  sim_validation
├── scripts/   nodes: detector_node  camera_node  canopy_scanner_node  crop_registry_node  voxel_map_server  row_scan_mission
│              3D map: build_voxel_map  process_survey  survey_push.sh  evaluate_map  make_test_wall
│              checks: check_camera_mount  check_costmaps  check_moveit_wall  validate_run   other: row_scan_split.sh  export_for_rpi  prepare_dataset
├── config/    scanner.yaml  servo.yaml  camera_c270.yaml  vegetables.yaml  vegetables_sim.yaml  nav2_voxel_layer.yaml  row_planes*.yaml
├── agrobot_vegetable_scanner/   camera  geometry  registry_db  scanner_logic   voxel/ (bag_io refine mvs patchmatch voxel_grid raycast consumers survey relocalize gt_eval)
├── veg_maturity/   detector  color_maturity  pipeline  config  visualize  cli       (detection + maturity library)
├── test/      15 pytest files
```

## File reference

### `launch/`

| File | What it does |
|---|---|
| `scanner.launch.py` | The crop-scanner stack: detector + `moveit_servo` + `canopy_scanner` + `crop_registry`; each part can be switched off. Real robot (hardware RPi; `move_group` and `arm_controller` come from `hardware.launch.py`) or simulation (`sim:=true`, OpenCV colour detector, used by `sim_validation`). Arguments: `sim`, `detector`, `servo`, `scanner`, `registry`, `scanner_enabled`, `scan_side` (left\|right), `voxel_map` (dir or `voxels.npz`; empty = legacy row planes), `hold_wrist` (hold the camera still, used while mapping), `row_planes`, `data_dir`, `model` (`.onnx`, or a YOLOE `.pt` which selects the YOLOE backend at 640 px), `cpus` (2,3) / `nice` (10: the detector's cores and priority so ros2_control is not starved), `image_topic`. |
| `detector.launch.py` | The detector alone: on the PC, from the robot's camera stream over the PC link (`image_topic:=/camera/image_raw/compressed model:=<onnx or .pt>`, run it in domain 77); on the hardware RPi with a USB camera (old way). |
| `row_scan.launch.py` | One-command row scan (see above): moveit_servo + scanner + registry + `row_scan_mission.py`. Arguments: `row_length` (required), `scan_side`, `data_dir`, `speed` (0 = Nav2's own limit), `servo`, `voxel_map` (default: the current map's voxels; a red banner and no scan if missing), `row_planes` (legacy), `sim`. |
| `sim_validation.launch.py` | One-command simulation validation: Gazebo with `agrobot_gazebo` `worlds/agricultural_row.sdf`, Nav2 localization on its map, moveit_servo, scanner, registry, then the mission drives the lane and prints the validation report. Arguments: `gui`, `foxglove`, `mission`, `speed` (0.12), `data_dir`, `stack` (default\|emra), `voxel_map`, `record` (also record a survey bag). |

### `scripts/` (installed to `lib/agrobot_vegetable_scanner`; run with `ros2 run agrobot_vegetable_scanner <name>`)

| File | What it does |
|---|---|
| `detector_node.py` | The detector node: `veg_maturity` pipeline (detection + colour maturity) on a USB camera (`source >= 0`) or an image topic (`source: -1`). Publishes `/vegetable_maturity/detections_2d`, the frame used, an annotated feed and a JSON report. |
| `camera_node.py` | The arm webcam on the hardware RPi (started by `hardware.launch.py`): a capture thread keeps only the newest frame, a publish thread JPEG-encodes it at `fps` (best effort, depth 1, capture-time stamps) -> `/camera/image_raw/compressed` + `/camera/camera_info` (from the calibration YAML). |
| `canopy_scanner_node.py` | ROS wrapper of the scanner state machine (`scanner_logic.py`): sweep, stop and centre on a fruit (visual servoing), peek, advance; drives `moveit_servo` and the base speed limit. |
| `crop_registry_node.py` | Locates every detection in the voxel map (`geometry.Locator`), de-duplicates into the SQLite registry (`registry_db.py`) and publishes the Foxglove markers and stats. |
| `voxel_map_server.py` | Serves a saved voxel map: `/voxel_obstacles` (occupancy grid in the robot's height band for the Nav2 costmaps), `/voxel_map/cloud` (point cloud for Foxglove / RViz) and the collision boxes for MoveIt's planning scene. Started by `autonomy.launch.py` when a voxel layer is used. |
| `row_scan_mission.py` | The mission of `row_scan.launch.py`: checks the preconditions, drives the row out and back with Nav2, switches the scanner on and off, counts the registered vegetables and prints the result. Also drives the lane in `sim_validation` and prints the validation report. |
| `build_voxel_map.py` | Builds the 3D voxel map from a survey bag (offline, PC): poses -> pose refinement -> multi-view stereo -> fusion. `[<survey>] [--out DIR] [--poses auto\|tf\|relocalize\|gt] [--no-refine] [--patchmatch N] [--max-depth] [--agree] ...`. Writes `voxels.npz`, `cloud.ply`, `build_report.json`. |
| `process_survey.py` | PC side of the survey round trip: takes the newest pushed survey in `~/ros2_ws/data/surveys`, builds the map and sends the result back to the robot (`--robot user@host`, `--local`, `--no-push`). |
| `survey_push.sh` | Robot side: copies a finished mapping run (`<name>.yaml/.pgm` + `<name>_3d/`) to the PC with rsync and, once that worked, deletes the recording on the robot. Run by `autonomy.launch.py` when mapping stops (needs `AGROBOT_PC` in `/etc/default/agrobot`). |
| `evaluate_map.py` | Scores a voxel map against the simulation's ground-truth solids (`agrobot_gazebo/worlds/gt_geometry.yaml`): accuracy, completeness per object, 2D band IoU. |
| `validate_run.py` | Compares a crop-registry database with the simulation's capsicum ground truth: recall, precision, 3D RMSE, deduplication ratio, maturity agreement. |
| `make_test_wall.py` | Writes a tiny synthetic voxel map (a wall 16 cm beside the robot) for testing the voxel consumers. |
| `check_costmaps.py` | In the running sim: counts obstacle cells the costmaps show at the beds, with and without the voxel layer. |
| `check_moveit_wall.py` | With the test wall served: samples random arm poses and counts how many MoveIt rejects because of the voxel boxes. |
| `check_camera_mount.py` | Camera mount check with the calibration board flat on the floor: prints where the camera thinks the board is and, with `--ahead` / `--left` measured by tape, the `camera_pitch` / `camera_yaw` correction (2 cm is fine). |
| `row_scan_split.sh` | Run on the PC: the row scan split over both RPis (scanner, registry, mission on the hardware RPi; moveit_servo on the telemetry RPi; the current voxel map copied first). `row_scan_split.sh <row length m>`. |
| `export_for_rpi.py` | Exports a YOLO / YOLOE model to a small ONNX file for the Raspberry Pi. |
| `prepare_dataset.py` | Dataset scaffolding and colour-based maturity auto-labelling for training. |

### `config/`

| File | What it is |
|---|---|
| `scanner.yaml` | `canopy_scanner` + `crop_registry` parameters: sweep centre / amplitude, `high_conf_thresh` (0.45), `confirm_frames`, `pause_base`, `pause_speed` (0.001), `pause_budget_s` / `pause_window_s`, `coverage_speed_limit` (false: the cap ~0.07 m/s stalled the real motors), advance distance, registry `merge_radius`, `confirm_count`. |
| `servo.yaml` | `moveit_servo` for the arm: JointJog in from the scanner, output to the same `arm_controller` MoveIt uses (commands kept below 1.0 rad/s). |
| `camera_c270.yaml` | Calibration of the Logitech C270 at 640 x 360 MJPG (fx = fy about 657 px, rms 0.61 px, 2026-12-11); `camera_calibration:=<this file>` in `HARDWARE_ARGS`. |
| `vegetables.yaml` | Colour and maturity profiles (HSV / CIELAB bands) per vegetable, incl. `capsicum`. |
| `vegetables_sim.yaml` | The profile for the simulation's OpenCV detector (no green bands: every sim leaf is green; the sim capsicums are red / orange / yellow). |
| `nav2_voxel_layer.yaml` | Overlay loaded last by `autonomy.launch.py` with a voxel map: adds `voxel_map_server`'s obstacles to both costmaps (`use_maximum`). |
| `row_planes.yaml`, `row_planes_sim.yaml` | Legacy hand-measured row planes (real field / generated for the sim) used only when no voxel map is given. |

### `agrobot_vegetable_scanner/` (Python library, ROS-free apart from the nodes that import it)

| File | What it is |
|---|---|
| `scanner_logic.py` | The canopy-scanner state machine (SWEEP -> IBVS_CENTER -> OCCLUSION_PEEK -> ADVANCE) as pure functions of detections, joint states and speed; returns joint velocities for `moveit_servo` and whether to pause the base. Unit tested. |
| `geometry.py` | Monocular ray geometry: pixel -> ray -> first surface of the voxel map (`Locator`), size-based fallback, legacy row planes. |
| `registry_db.py` | SQLite crop registry with spatial de-duplication (running-average position, `obs_count`, `confirmed`, review flag). |
| `camera.py` | Frame grabber (newest frame only), intrinsics, and the board-pose / aim-error maths of `check_camera_mount.py`. |
| `voxel/bag_io.py` | Reads a survey bag: camera keyframes with map-frame poses, lidar points per keyframe. |
| `voxel/refine.py` | Bundle adjustment of the camera poses from the images (one camera-on-robot correction + intrinsics + small per-frame corrections). |
| `voxel/mvs.py` | Plane-sweep multi-view stereo with semi-global matching and the multi-view consistency filter (torch / CUDA). |
| `voxel/patchmatch.py` | Optional PatchMatch stereo (tilted plane per pixel), several times slower. |
| `voxel/voxel_grid.py` | Log-odds voxel grid fused from depth maps and lidar hits; cleaning filters; `voxels.npz` I/O. |
| `voxel/raycast.py` | Where a camera ray meets the voxel map (numpy only: runs on the RPis). |
| `voxel/consumers.py` | Pure functions of the consumers: 2D obstacle grid for Nav2, boxes for MoveIt. |
| `voxel/survey.py` | Where a map's survey folder lives (`<map>_3d/`), latest survey, current voxel map, the red banner; re-exports `maps_dirs` from `agrobot_navigation.maps`. |
| `voxel/relocalize.py` | Re-localises a survey against its final map with the EMRA localizer (undoes slam_toolbox loop-closure jumps). |
| `voxel/gt_eval.py` | The ground-truth scoring behind `evaluate_map.py`. |

### `veg_maturity/` (detection + maturity library)

| File | What it is |
|---|---|
| `detector.py` | Detection backends: YOLOE, YOLO-World, custom YOLO, pure ONNX Runtime, OpenCV colour. |
| `color_maturity.py` | HSV + CIELAB maturity analysis with foreground-mask refinement. |
| `pipeline.py` | End-to-end detection + maturity pipeline (`VegetableMaturityPipeline`). |
| `config.py` | Loader / schema of the colour profiles in `vegetables*.yaml`. |
| `visualize.py` | Annotated boxes, masks and maturity bars. |
| `cli.py` | Command line: `python3 -m veg_maturity.cli predict ...`, training, export. |
| `__init__.py` | Package marker / exports. |

### `test/` (`colcon test --packages-select agrobot_vegetable_scanner`, 77 tests)

`test_scanner_core.py` (the state machine), `test_raycast.py`, `test_voxels.py` (fusion, cleaning, consumers), `test_mvs.py`, `test_refine.py`,
`test_patchmatch.py` (stereo on synthetic scenes), `test_bag_io.py`, `test_survey.py`, `test_survey_push.py`, `test_survey_roundtrip.py`
(push / process / push back), `test_gt_eval.py`, `test_camera.py` (frame grabber, board pose, aim error), `test_maturity.py`,
`test_pipeline.py`, `test_onnx_backend.py` (detection).

### Other

| File | What it is |
|---|---|
| model weights | Not in the package: `<workspace>/data/models/` (default detector model `capsicum_416.onnx`, the YOLOE folder `yoloe-26l/`); see `SETUP.md`. |
| `CMakeLists.txt`, `package.xml` | `ament_cmake_python` for the two Python packages, installs the scripts, `config launch`, 15 pytest tests. |

## Nodes: topics and behaviour
| Node | What it does |
|---|---|
| `detector_node.py` | `veg_maturity` pipeline: detection + colour maturity, from a USB camera (`source >= 0`) or a topic (`source: -1`, `image_topic`). Publishes `/vegetable_maturity/detections_2d` (`Detection2DArray`: `class_id` = vegetable, `score` = confidence, `id` = maturity stage), the exact frame used, the annotated feed and a JSON report. |
| `canopy_scanner_node.py` | 20 Hz state machine → `JointJog` to moveit_servo, built for a slow, unreliable detector (~1 Hz on an RPi) and slow hobby servos. Every detection becomes a map point; a PID (yaw, wrist) keeps the camera on it between detections. **SWEEP** (camera sweeps the row; the base speed cap `coverage_speed_limit` is off on the real robot, the motors cannot hold the ~0.07 m/s it asks for) → **IBVS_CENTER** (a fruit not yet handled stops the base and is centred; verified after `confirm_frames` centred detections with conf ≥ `high_conf_thresh` 0.45) → **OCCLUSION_PEEK** (view from above, then from below) → **ADVANCE** (creep `advance_dist`, re-check, up to `max_advances`), then it is flagged for review (`/scanner/unresolved`). The base pause is a Nav2 speed limit of 0.001 on `/speed_limit`, which the EMRA controller turns into a full stop; at most `pause_budget_s` (50 s) per `pause_window_s` (60 s) so Nav2's progress checker (0.2 m per 60 s) never aborts. Publishes `/scanner/{state,pixel_error,verified,unresolved,debug_image/compressed}`. |
| `crop_registry_node.py` | Ray through the box centre → `map` → voxel map → SQLite merge within `merge_radius` (running-average position, `obs_count`, label + snapshot replaced only by a higher confidence, `confirmed` at `obs_count >= 3`). A small cluster (< 20 % of the sightings) next to a big one is folded into it once it has not been seen for 5 s. Unresolved vegetables get `needs_review = 1`. Publishes `/registry/markers` and `/registry/stats`. |
| `servo_node` (moveit_servo) | `config/servo.yaml`: JointJog in, `JointTrajectory` out to the same `arm_controller` MoveIt uses. |

The logic is ROS-free and unit tested: `agrobot_vegetable_scanner/{scanner_logic,geometry,registry_db}.py`.

## Real robot parts (hardware RPi)
```bash
ros2 launch agrobot_vegetable_scanner scanner.launch.py        # detector + servo + scanner + registry
ros2 launch agrobot_vegetable_scanner detector.launch.py       # detector only
```
Needs `ros-jazzy-moveit-servo` (on the telemetry RPi for the split scan) and, for the ONNX backend, `onnxruntime`. The
default model is `<workspace>/data/models/capsicum_416.onnx` (not in git), or `model:=<path>`. The detector runs on cores
`cpus:=2,3` at `nice:=10` so ros2_control / EKF keep cores 0-1. `scan_side` can be switched at run time:
`ros2 param set /canopy_scanner scan_side right`. Camera calibration and the mount check: navigation README.
Offline detector tools: `veg_maturity/cli.py`, `scripts/prepare_dataset.py`, `scripts/export_for_rpi.py`.

## Simulation validation (PC)
```bash
ros2 launch agrobot_vegetable_scanner sim_validation.launch.py            # gui:=false  foxglove:=false  speed:=0.12
ros2 run agrobot_vegetable_scanner validate_run.py --db ~/ros2_ws/data/crop_registry/sim/crop_registry.db   # re-score
```
Build with `colcon build --base-paths src/AgroBot ...` while `~/ros2_ws/src/AgroBot-backup` exists (same package names).
Gazebo (`agrobot_gazebo/worlds/agricultural_row.sdf`) + Nav2 (localization, known start pose) + the scanner stack; `row_scan_mission.py`
drives up the lane and back and prints recall / precision, 3D RMSE and deduplication. The world is generated (seeded) by
`agrobot_gazebo/scripts/generate_row_world.py` (world, `worlds/ground_truth.yaml`, Nav2 map, textures, all in `agrobot_gazebo`); the sim detector is the OpenCV
colour backend with `config/vegetables_sim.yaml`, degraded to behave like the RPi model. Foxglove: import
`agrobot_bringup/foxglove/layouts/agrobot_crop_scanner.json`. Result (`row_length:=3.0`, EMRA stack): 5 confirmed, all real (within 1-2 cm), of the 6
capsicums in reach.

## Tests
`colcon test --base-paths src/AgroBot --packages-select agrobot_vegetable_scanner`: synthetic scenes (depth error,
consistency filter), voxel fusion, bag poses, pose refinement, box merging, and the ground-truth scorer.
