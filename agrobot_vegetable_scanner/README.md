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
   source ~/agrobot_pc_link.sh && ros2 launch agrobot_vegetable_scanner detector.launch.py image_topic:=/camera/image_raw/compressed model:=$HOME/agrobot_models/yoloe-26l/yoloe-26l-seg.pt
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
   `~/agrobot_crop_registry/row_<time>/` (`crop_registry.db` + `images/`). Copy it to the PC:
   `scp -r rpi@agro.local:agrobot_crop_registry/row_<time> ~/crop_scan`.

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
a monocular distance estimate (`fruit_size` 7 cm: d = fx * 0.07 / width); each ray takes the surface it crosses
**nearest** that estimate within [d/2, 1.25 d] (a ray that misses a fruit absent from the map would otherwise land on
the stem / bed / soil behind it). The fruit centre is the median of those distances + `fruit_radius` (3.5 cm) along the
centre ray. When no ray finds a fitting surface the size estimate alone places it (`size_fallback`; registry stat
`size_only`). Legacy: without `voxel_map` the row planes (`row_planes`) are used.

## PC link (camera to the PC, detections back)
The hardware RPi's boot service publishes the arm webcam (`camera_node.py`: newest frame only, JPEG at `camera_fps`, best
effort, capture-time stamps) and runs `agrobot_bringup/launch/pc_link.launch.py`: `domain_bridge` forwards only
`/camera/image_raw/compressed` + `camera_info` to the PC's ROS domain (`pc_domain`, 77) and the detections (+ the frames
they were made on) back. The robot's own DDS stays Ethernet-only. Set up once: `sudo apt install ros-jazzy-domain-bridge`
on the hardware RPi and the PC, and add the `<Domain id="77">` block of `agrobot_bringup/config/cyclonedds_pc_link.xml`
to the hardware RPi's `~/cyclonedds.xml` (Wi-Fi interface, PC as peer; the PC uses only that block via
`CYCLONEDDS_URI` and `ROS_DOMAIN_ID=77`, which `~/agrobot_pc_link.sh` sets).

## Nodes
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
default model is `weights/capsicum_416.onnx` (kept outside git), or `model:=<path>`. The detector runs on cores
`cpus:=2,3` at `nice:=10` so ros2_control / EKF keep cores 0-1. `scan_side` can be switched at run time:
`ros2 param set /canopy_scanner scan_side right`. Camera calibration and the mount check: navigation README.
Offline detector tools: `veg_maturity/cli.py`, `scripts/prepare_dataset.py`, `scripts/export_for_rpi.py`.

## Simulation validation (PC)
```bash
ros2 launch agrobot_vegetable_scanner sim_validation.launch.py            # gui:=false  foxglove:=false  speed:=0.12
ros2 run agrobot_vegetable_scanner validate_run.py --db ~/agrobot_crop_registry/sim/crop_registry.db   # re-score
```
Build with `colcon build --base-paths src/AgroBot ...` while `~/ros2_ws/src/AgroBot-backup` exists (same package names).
Gazebo (`worlds/agricultural_row.sdf`) + Nav2 (localization, known start pose) + the scanner stack; `row_scan_mission.py`
drives up the lane and back and prints recall / precision, 3D RMSE and deduplication. The world is generated (seeded) by
`scripts/generate_row_world.py` (world, `worlds/ground_truth.yaml`, Nav2 map, textures); the sim detector is the OpenCV
colour backend with `config/vegetables_sim.yaml`, degraded to behave like the RPi model. Foxglove: import
`foxglove/foxglove_layout.json`. Result (`row_length:=3.0`, EMRA stack): 5 confirmed, all real (within 1-2 cm), of the 6
capsicums in reach.

## Tests
`colcon test --base-paths src/AgroBot --packages-select agrobot_vegetable_scanner`: synthetic scenes (depth error,
consistency filter), voxel fusion, bag poses, pose refinement, box merging, and the ground-truth scorer.
