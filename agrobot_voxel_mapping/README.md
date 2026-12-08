# agrobot_voxel_mapping

Offline 3D voxel map from the arm's single camera: **multi-view plane-sweep stereo** with known camera poses (the EMRA
localizer for the base, the arm's joint states for the camera), fused into a log-odds voxel grid. Used as an **obstacle
map for Nav2** (things outside the lidar plane) and **for MoveIt** (planning-scene boxes). Runs on the PC (GPU
optional); the RPis only record and, later, load the finished map.

```
survey run ──► bag ──► build_voxel_map.py ──► voxels.npz ──► voxel_map_server ──┬─► /voxel_obstacles ─► Nav2 costmaps
(/camera/image_raw/compressed, camera_info,   (poses from TF, depth per          ├─► MoveIt planning scene (boxes)
 /tf, /tf_static, /joint_states)               keyframe, fusion)                 └─► /voxel_map/cloud ─► Foxglove 3D
```

## How it works
1. **Poses** (`bag_io.py`): every `/tf` and `/tf_static` goes into a `tf2_ros.Buffer`; the camera pose in `map` is looked
   up at each image stamp (EMRA `map→odom` × EKF `odom→base_footprint` × the arm chain from `robot_state_publisher`).
   A frame becomes a *keyframe* when the camera moved ≥ 3 cm or turned ≥ 5°.
2. **Depth** (`mvs.py`, torch): for each keyframe, 4 neighbours with a 3–15 cm baseline and a similar view direction;
   96 fronto-parallel planes (uniform in inverse depth, 0.2–2 m); each neighbour is warped by the plane-induced
   homography and compared with 7×7 ZNCC; the best 2 neighbours are averaged per pixel (occlusion robust); sub-plane
   refinement; pixels with low texture, a weak or ambiguous minimum are dropped; finally only depths that agree (3 %)
   with a neighbour's own depth map survive. No rectification: the baseline can come from the base driving or the arm
   swinging the camera.
3. **Fusion** (`voxel_grid.py`): 2 cm log-odds grid; rays give free space up to the surface and an occupied voxel at it
   (once per frame); a voxel is occupied with log-odds > 0.85 **and** ≥ 2 hits (a depth outlier in one frame is not
   enough).

## Use: four commands (simulation)
```bash
# 1. the robot in Gazebo (rviz:=true opens RViz with MotionPlanning: drag the arm, plan, drive from the Nav2 panel)
ros2 launch agrobot_gazebo sim.launch.py world:=agricultural_row rviz:=true [gui:=false]

# 2. mapping WITH recording: slam_toolbox builds the map (no EMRA localizer here) while the camera, TF and joints are recorded
ros2 launch agrobot_navigation autonomy_emra.launch.py mode:=mapping sim:=true record:=true
#    drive (teleop, RViz) and move the arm; Ctrl-C saves   maps/sim/map_<time>.{pgm,yaml}   and   maps/sim/map_<time>_3d/{bag, params, survey_info.yaml}

# 3. offline analysis (PC): picks the newest <map>_3d survey by itself; re-localises it if slam closed a loop (below)
ros2 run agrobot_voxel_mapping build_voxel_map.py            #  -> map_<time>_3d/{voxels.npz, cloud.ply, build_report.json}

# 4. use it: the latest map + its voxel layer (no layer found -> big red warning, default EMRA localization)
ros2 launch agrobot_navigation autonomy_emra.launch.py mode:=localization sim:=true voxel:=true initial_pose:=0,0,0
```
Drop `sim:=true` (and `rviz`) on the real robot; the same names apply to `autonomy.launch.py` (DWB + AMCL). `map_name:=X`
chooses another map in 2 and 4 (the survey always sits beside the map). In the agricultural_row world give the start pose
(`initial_pose:=` for the EMRA stack, plus `global_localize:=false` for `autonomy.launch.py`): the lane looks the same
along its length, so a global search from one scan is ambiguous. `build_voxel_map.py` also takes a survey
directory or a bag explicitly. Score against the simulation ground truth: `ros2 run agrobot_voxel_mapping evaluate_map.py <map>_3d`.
Other ways in: `sim_validation.launch.py ... record:=true` (scripted survey, bag in `~/agrobot_voxel_surveys/`),
`voxel_map:=<dir>` (explicit layer, any mode that localizes), `voxel_map_server.launch.py map:=<dir>` (MoveIt + Foxglove only).

`voxel:=true` / `voxel_map:=` add `config/nav2_voxel_layer.yaml` to both costmaps (a `StaticLayer` on `/voxel_obstacles` with
`use_maximum`, obstacles only; the grid is published on exactly the geometry of `/map`, because a second StaticLayer of
another size makes Nav2 resize the costmap and the first layer's map is lost) and start `voxel_map_server`, which also sends the voxels within 0.6 m of the robot to
MoveIt as the collision object `voxel_map` (merged into boxes; re-sent when the robot moves 5 cm or turns 3 deg, because MoveIt fixes an object in its planning frame when it is added). Without
them nothing changes. The 3D cloud is in the crop-scanner Foxglove layout (`/voxel_map/cloud`). Each voxel carries the mean
camera colour of the pixels that hit it (`rgb` in `voxels.npz` / `cloud.ply`; maps built earlier have none and are coloured by height).

`--poses gt` (simulation) uses the true camera poses instead of the EMRA ones, to tell stereo error from localisation
error.

## slam_toolbox loop closures (`--poses`)
slam_toolbox publishes `map -> odom` as it is at the time. When it closes a loop it corrects the map and its pose graph,
but the bag keeps the old `map -> odom` for everything recorded before the closure: those frames would be placed where
the map used to be, and the voxel layer would not line up with the saved map.

- `record:=true` also records `/scan` and `/odometry/filtered`; `loop_closure:=false` on the mapping launch turns loop
  closing off (no jumps, but the drift stays in the map).
- `build_voxel_map.py` reports every step in the recorded `map -> odom` of at least `--jump-cm` (3) / `--jump-deg` (0.5)
  (`map_odom_jumps` in `build_report.json`).
- `--poses relocalize` (`relocalize.py`): the bag's `/scan`, `/tf`, `/tf_static` and `/odometry/filtered` are played back
  (sim time, 1x, `--relocalize-rate`) into `map_server` with the **saved final map** and the EMRA localizer (the survey's
  own `params/nav2_params_emra.yaml`), started at the recorded pose of the first scan. The map frame starts where mapping
  started, so the localizer only tracks and the lane's ambiguity does not matter. Its poses (`/amcl_pose`, scan-stamped)
  replace the recorded `map -> odom`; saved as `relocalized_poses.csv` and reused next time (`--redo-relocalize`). It
  runs in a private ROS domain restricted to localhost: a running simulation or robot is not touched.
- `--poses auto` (default) = `relocalize` when a jump was found, else `tf`. If the re-localisation fails (an old bag
  without `/scan`) it falls back to `tf` with a warning; `voxel:=true` then prints a warning that the layer may be
  misaligned.

Gazebo test (agricultural_row, up the lane, back past the start, 1 m out again: slam closed the loop twice, the larger
jump 11.7 cm), base pose against the simulator's true pose at the 441 re-localised stamps:

| | mean | max |
|---|---|---|
| recorded (slam_toolbox at the time) | 3.2 cm | 12.3 cm |
| re-localised against the final map | 2.7 cm | 5.0 cm |

The maps built from the same bag score alike here (median accuracy 0.7 / 0.7 / 0.8 cm, completeness within 5 cm 43 / 46 /
46 % for tf / relocalize / true poses): the jumps were small and most keyframes came after them. Longer runs with more
odometry drift give larger jumps, and the re-localisation then matters more.

## Results (Gazebo `agricultural_row` world, one lane up and back, EMRA poses, 2 cm voxels, ~2 min on an RTX 3050)
435-460 keyframes, 5.8 M valid depth pixels, 43 k occupied voxels. Scored against `worlds/gt_geometry.yaml`
(`evaluate_map.py`); completeness counts only the surface that faces the lane:

| | EMRA poses (what the robot has) | true poses (`--poses gt`) |
|---|---|---|
| accuracy (map voxel to nearest true surface) | median 1.5 cm, mean 2.3 cm | median 1.0 cm, mean 1.9 cm |
| map voxels within 3 / 5 cm of a true surface | 70 % / 90 % | 90 % / 98 % |
| completeness within 5 cm: beds / stems | 82 % / 88 % | 97 % / 97 % |
| completeness within 5 cm: capsicums / leaves | 79 % / 72 % | 87 % / 81 % |
| 2D footprint IoU in the 5-45 cm band | 0.42 | 0.54 |

EMRA's own pose error on this run was 2.2 cm on average (max 7.6 cm, yaw 0.09 deg), which accounts for the difference
between the two columns. Soil, crates, the fence and the tank are mostly outside what the camera looked at (the camera
faces the rows), so the overall completeness (38 %) is dominated by unseen ground and is not a useful number.

**Texture matters most.** The first sim world had smooth dark soil (median local contrast 0.003): only 1.8 % of the
pixels got a depth and the beds were 2 % complete. With realistic soil texture (`generate_row_world.py`) the same
pipeline gives the numbers above. Real soil is textured; a plain painted floor or a white wall would fail the same way.

### Consumers (Gazebo, EMRA stack, robot driven 2.6 m up the lane)
| | without the map | with `voxel_map:=` |
|---|---|---|
| local costmap, lethal cells at the lane-facing bed faces (lidar sees nothing there: the beds are 8 cm tall) | 0 -> 3 | 30 -> **158** |
| global costmap (the sim's static map already contains the beds) | 7305 obstacle cells | 7299 (unchanged, no static obstacle lost) |
| MoveIt planning scene | empty | `voxel_map`, 188 boxes within 0.6 m of the robot |

MoveIt check with a synthetic wall 16 cm beside the robot: 22 of 300 random arm states are in collision, every one with
`voxel_map` (and none without it). The arm only reaches ~0.3 m, so in the real rows (bed faces 0.47 m from the lane
centre) it cannot touch the beds from the lane; the box map matters when the robot drives closer to the rows or for leaves
that overhang the lane.

## On the real robot
- Record `/camera/image_raw/compressed`, `/camera/camera_info`, `/tf`, `/tf_static`, `/joint_states`. The detector node
  owns the USB camera: it needs to publish the compressed stream (a `raw_fps` parameter, planned) — not done yet.
- Calibrate the C270 intrinsics first (checkerboard); the defaults are estimates.
- The arm servos are open loop: the joint states are a slew-limited estimate, so arm-pose error goes straight into
  the depth. Base-motion baselines (EMRA / EKF) are the reliable ones.
- The map is a static snapshot: plants grow and move; re-survey to refresh it.

## Tests
`colcon test --base-paths src/AgroBot --packages-select agrobot_voxel_mapping`: synthetic scenes rendered from known
poses (depth error, rejection of flat regions, the consistency filter), voxel fusion, the 2D height-band projection,
box merging, and the ground-truth scorer.
