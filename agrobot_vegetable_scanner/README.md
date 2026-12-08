# agrobot_vegetable_scanner

Monocular active-vision crop scanner for AgroBot: the arm camera sweeps the crop row, visually servos onto uncertain
detections, localises every vegetable in the `map` frame by intersecting its camera ray with the crop-row plane, and
keeps a de-duplicated SQLite registry. Includes the vegetable detector (`veg_maturity`, moved here from
`~/vegetable-maturity-detector`) and a Gazebo validation world with ground truth.

```
/camera ──► vegetable_detector ──► /vegetable_maturity/detections_2d ──┬──► canopy_scanner ──► moveit_servo ──► arm_controller
            (veg_maturity: ONNX     (vision_msgs, + frame/compressed)   │    (SWEEP / IBVS_CENTER / PEEK / ADVANCE)
             on the robot, OpenCV                                       └──► crop_registry ──► SQLite + /registry/markers
             colour model in sim)                                            (ray ∩ row plane, TF at the image time)
```

## Nodes

| Node | What it does |
|---|---|
| `detector_node.py` (`vegetable_detector`) | `veg_maturity` pipeline: detection + colour maturity. Camera mode (`source >= 0`, USB camera, publishes `/camera/camera_info` from the `fx fy cx cy` parameters) or topic mode (`source: -1`, `image_topic`). The newest frame is processed in its own thread. Publishes `/vegetable_maturity/detections_2d` (`vision_msgs/Detection2DArray`: `class_id` = vegetable, `score` = confidence, `id` = maturity stage), the exact frame used (`/vegetable_maturity/frame/compressed`), the annotated feed and the JSON report. |
| `canopy_scanner_node.py` | 20 Hz state machine → `control_msgs/JointJog` to moveit_servo, built for a slow, unreliable detector (~1 Hz on the RPi, misses) and slow hobby servos (MG90 / MG995: `max_vel` 0.35 rad/s, `max_acc` 0.8 rad/s²). Every detection becomes a map point (ray × row plane); the **target is that point**, projected into the image every tick with the current arm pose, and a **PID** (yaw on the horizontal, wrist on the vertical angle error) centres it smoothly between detections; each matching detection refines the point. **SWEEP**: yaw faces the row (`scan_side`), wrist pitch sweeps; frequency grows with base speed but is capped at `frames_per_sweep` (8) detector frames per period, using the **measured** detection rate, and the base is capped (`coverage_speed_limit`, Nav2 `/speed_limit`) so footprints still overlap: ~0.05 m/s with a 1 Hz detector. **IBVS_CENTER**: every vegetable not handled yet (`visited_radius`) **stops the base** and is centred; *verified* after `confirm_frames` fresh, centred detections with conf ≥ `high_conf_thresh` off the border. **OCCLUSION_PEEK** (not confident, lost, or `center_timeout_s`): the PID stays on the target while the shoulder goes upright (camera highest: **view from above**) and then leans in (lowest / closest: **view from below**), `peek_hold_s` each. **ADVANCE**: still not verified → the base creeps on `advance_dist` (camera locked on the target) and it is re-checked, up to `max_advances`; each re-check is centring only (`recheck_timeout_s`); then it is **flagged for review** (`/scanner/unresolved`). The base pause is a near-zero Nav2 speed limit on `/speed_limit` (DWB and EMRA honour it), capped at `pause_budget_s` (50 s) per `pause_window_s` (60 s) to stay within Nav2's progress checker (0.2 m per 60 s). Publishes `/scanner/state`, `/scanner/pixel_error`, `/scanner/verified`, `/scanner/unresolved`, `/scanner/debug_image/compressed`. |
| `crop_registry_node.py` | Ray through the box centre → `map` (camera in `odom` at the image time × latest `map → odom`) → nearest row plane (`row_planes*.yaml`, 0 < t ≤ `d_max`) → SQLite merge within `merge_radius` (running-average position, `obs_count`, label + snapshot replaced only by a higher confidence, `confirmed` at `obs_count >= 3`). A small cluster (< 20 % of the sightings) within 1.5 × the merge radius of a big one is folded into it once it has not been seen for 5 s: a partial view of the same fruit (a sliver beside a leaf) has a biased box centre. Vegetables the scanner reports unresolved get `needs_review = 1` (orange marker, "? review" label). Publishes `/registry/markers` (confirmed = coloured by maturity + label, candidates = grey, row planes, live ray) and `/registry/stats` (JSON). |
| `servo_node` (moveit_servo) | `config/servo.yaml`: JointJog in, `JointTrajectory` out to the same `arm_controller` MoveIt uses (no controller switching). |

The logic is ROS-free and unit tested: `agrobot_vegetable_scanner/{scanner_logic,geometry,registry_db}.py`.

Database: `<data_dir>/crop_registry.db` (table `vegetables`: `id, veg_type, maturity, confidence, map_x, map_y, map_z,
obs_count, confirmed, image_path, last_seen, needs_review`) and snapshots in `<data_dir>/images/`.

## Simulation validation (PC)

```bash
ros2 launch agrobot_vegetable_scanner sim_validation.launch.py            # gui:=false  foxglove:=false  speed:=0.12
```
Build with `colcon build --base-paths src/AgroBot ...` while `~/ros2_ws/src/AgroBot-backup` exists (it holds packages
with the same names).

Gazebo (`worlds/agricultural_row.sdf`) + Nav2 (localization on `worlds/agricultural_row_map`, AMCL, known start pose)
+ the scanner stack + foxglove_bridge, then `row_scan_mission.py` drives up the lane and back (the scanner scans its
left side, so it sees both rows) and prints the `validate_run.py` report: recall / precision, 3D RMSE, deduplication
ratio. The registry is cleared at every start (`data_dir:=~/agrobot_crop_registry/sim`). Re-score any database:
```bash
ros2 run agrobot_vegetable_scanner validate_run.py --db ~/agrobot_crop_registry/sim/crop_registry.db
```
The world is generated (seeded): `scripts/generate_row_world.py` writes the world, `worlds/ground_truth.yaml`,
`config/row_planes_sim.yaml`, the Nav2 map and the textures. The sim detector is the OpenCV colour backend with
`config/vegetables_sim.yaml` (no green bands: every leaf is green), so no model weights are needed; it is degraded to
behave like the model on the RPi (`max_rate_hz` 1, `extra_latency_s` 0.6, `drop_prob` 0.25, `conf_noise` 0.06).

Foxglove: import `foxglove/foxglove_layout.json` (generated by `agrobot_telemetry/scripts/generate_layouts.py`).

## Row scan on the real robot: one command (telemetry RPi)
```bash
# hardware RPi: the detector (it owns the USB camera)
ros2 launch agrobot_vegetable_scanner detector.launch.py
# telemetry RPi, with Nav2 in localization mode (Foxglove 'Localization'), robot at the start of the row facing along it
ros2 launch agrobot_vegetable_scanner row_scan.launch.py row_length:=5.0      # scan_side:=left  data_dir:=...  speed:=0
```
`row_scan.launch.py` starts moveit_servo, the canopy scanner (switched on only once the checks pass) and the crop
registry, and runs `row_scan_mission.py`:
1. **Checks** (refuses to move and exits otherwise): `/autonomy_manager/mode` is `localization` (when autonomy_manager
   runs), slam_toolbox is not running, the localizer (`emra_localizer` or `amcl`) and `bt_navigator` are active,
   `map -> base_footprint` exists, and the detector publishes `/vegetable_maturity/detections`.
2. **Drives** `row_length` m straight ahead of where the robot stands (its current heading), turns round and drives back
   to the start: with `scan_side:=left` it scans the row on its left going out and the other row coming back. Meanwhile
   the scanner sweeps, stops the base for IBVS centring and peeks, and the registry fills the database. The speed is
   capped by the scanner to what the detector can cover (`speed:=` sets Nav2's own limit for the drive and restores it).
3. **Counts** the vegetables registered during the run and exits; the launch then stops everything it started:
   ```
   ROW SCAN COMPLETE: 5 vegetable(s) counted (confirmed)
     + 2 unconfirmed candidate(s) (seen < 3 times), 7 registered in all; 4 flagged for review (...)
     confirmed by type: {'capsicum': 5}   by maturity: {'ripe': 5}
     database: ~/agrobot_crop_registry/row_<time>/crop_registry.db
   ```
   The confirmed count is the one to trust: a candidate seen once or twice is often a second, partial view of a fruit
   already counted. Each run gets its own database folder unless `data_dir:=` points at an existing one (then only the
   vegetables added by this run are counted).

Needs on the telemetry RPi: this package, `agrobot_moveit_config` and `ros-jazzy-moveit-servo` (or `servo:=false` and
moveit_servo running on the hardware RPi). `config/row_planes.yaml` must describe the real rows (measured on the map):
the registry places every detection on a row plane, so without planes nothing is registered.

Gazebo test (agricultural_row, `row_length:=3.0`, EMRA stack, simulated detector): refused while localization was not
running; then out 3 m and back in 117 s; 5 confirmed, all real (within 1-2 cm), of the 6 capsicums in reach; the sixth
was split into 2 unconfirmed candidates.

## Real robot (hardware RPi)

```bash
ros2 launch agrobot_vegetable_scanner scanner.launch.py        # detector + servo + scanner + registry
ros2 launch agrobot_vegetable_scanner detector.launch.py       # detector only
```
- Needs `ros-jazzy-moveit-servo` and, for the ONNX backend, `onnxruntime` (`pip install --user --break-system-packages onnxruntime`).
- Model: `weights/capsicum_416.onnx` (copy it from the RPi's old `~/vegetable-maturity-detector/weights/`), or `model:=<path>`.
- The detector runs on cores `cpus:=2,3` at `nice:=10` with 2 inference threads, so ros2_control / EKF keep cores 0–1.
- `config/row_planes.yaml`: measure your row faces on the real map. Camera intrinsics: `fx fy cx cy` of the detector
  (defaults ≈ C270 at 640×480, scaled to the capture size) — calibrate for accurate positions.
- `scan_side` can be switched at run time: `ros2 param set /canopy_scanner scan_side right`.

Offline detector tools (from the old repo): `veg_maturity/cli.py` (`python3 -m veg_maturity.cli predict ...`),
`scripts/prepare_dataset.py`, `scripts/export_for_rpi.py`.
