# agrobot_gazebo

The Gazebo Harmonic (gz sim) simulation of AgroBot: **the same ros2_control stack, topics and frames as the real robot**,
so Nav2, SLAM, the EKF, MoveIt and the camera scripts cannot tell the simulator from the hardware. It holds the launch
file, every world (crop field, maze, empty test and the three crop-row worlds used for the crop scanner and the 3D map),
the models, the generators that write the worlds, and the ground-truth files used to score the scanner and the voxel map.
Runs on: the PC.

## Quick start

```bash
sudo apt install ros-jazzy-gz-ros2-control ros-jazzy-joint-state-publisher-gui   # once
cd ~/ros2_ws && colcon build && source install/setup.bash

ros2 launch agrobot_gazebo sim.launch.py                         # crop field + Gazebo window
ros2 launch agrobot_gazebo sim.launch.py gui:=false              # headless (no GPU window)
ros2 launch agrobot_gazebo sim.launch.py world:=agricultural_row # crop-scanner / 3D-mapping world
ros2 launch agrobot_gazebo sim.launch.py world:=empty_test use_arm:=false
ros2 launch agrobot_bringup rviz.launch.py sim:=true             # the ONE RViz window (own terminal)
ros2 run teleop_twist_keyboard teleop_twist_keyboard             # drive: plain Twist on /cmd_vel
```

The sim launch starts **no RViz** and no navigation. Navigation in simulation (maps stay in `agrobot_navigation/maps/sim/`):

```bash
ros2 launch agrobot_navigation autonomy.launch.py mode:=mapping sim:=true                  # SLAM
ros2 launch agrobot_navigation autonomy.launch.py explore:=true sim:=true                  # autonomous mapping
ros2 launch agrobot_navigation autonomy.launch.py mode:=localization sim:=true map_name:=<map>
ros2 launch agrobot_navigation autonomy.launch.py stack:=emra mode:=localization sim:=true # EMRA stack
```
The matching map of the default world is `maps/sim/sim_field`, of `agro_maze` it is `maps/sim/agro_maze`, of the crop rows
`worlds/agricultural_row_map` (etc., below). Foxglove works in simulation too: `ros2 launch agrobot_bringup foxglove.launch.py sim:=true`.
Crop scanner validation (Gazebo + Nav2 + scanner, drives the row and prints recall / RMSE): `ros2 launch agrobot_vegetable_scanner sim_validation.launch.py`.

## What is simulated

| Real robot | Simulation |
|---|---|
| ESP32 drive + arm (`ESP32SystemInterface`) | `gz_ros2_control/GazeboSimSystem` (same joints and interfaces) |
| BNO085 (`imu_game`, `imu_mag`) | gz IMU sensors with the same names -> same ros2_control state interfaces -> same broadcasters (`/imu/data_game` 50 Hz, ...) |
| yaw -> fuzzy scheduler -> diff drive | yaw -> diff drive (`config/controllers_sim.yaml`; the scheduler tunes the ESP32's motor PID, which Gazebo does not have) |
| RPLidar + arm mask | gz `gpu_lidar` -> `/scan_raw` -> the **same** `laser_filter.yaml` chain -> `/scan` |
| arm-tip camera | gz RGB camera 640x480 @ 15 Hz -> `/camera/image_raw`, `/camera/camera_info`, frame `camera_optical_frame` |
| EKF | `agrobot_bringup/config/ekf.yaml`, `use_sim_time` |
| (no equivalent) | `/ground_truth/poses`: true poses of the dynamic models, for scoring localization (`TFMessage`; the first transform is the robot, the names are empty) |

Everything runs on `/clock`.

## Package layout

```
agrobot_gazebo/
├── launch/       sim.launch.py
├── config/       controllers_sim.yaml  ros_gz_bridge.yaml  agro_maze_goals.yaml
├── worlds/       agro_field  agro_maze  empty_test  agricultural_row  row_deep  row_wavy  (+ maps and ground truth of the row worlds)
├── models/       cabbage  carrot  tomato_plant  agro_textures
├── scripts/      generate_field_world.py  generate_maze_world.py  generate_map_world.py  generate_row_world.py
├── env-hooks/    agrobot_gazebo.dsv
├── CMakeLists.txt  package.xml
```

## File reference

### `launch/`

| File | What it does |
|---|---|
| `sim.launch.py` | The whole simulation. Starts gz sim (with the chosen world), spawns the robot from `agrobot_description` (xacro with `sim_mode:=true`), bridges clock / scan / camera / ground truth to ROS, loads the controllers (`agrobot_bringup/config/controllers.yaml` + `config/controllers_sim.yaml`), the laser filter chain, the EKF and, by default, MoveIt's `move_group`. Arguments: `world` (a name from `worlds/` or a path to a `.sdf`; default `agro_field`), `gui` (true), `use_arm` (true), `use_ekf` (true), `moveit` (true; needs `use_arm`), `rviz` (false: also open `agrobot_bringup rviz.launch.py sim:=true` after 6 s), `voxel_view` (false: the RViz window also shows the 3D voxel map), `x y z yaw` (spawn pose, default 0 0 0.05 0). |

### `config/`

| File | What it is |
|---|---|
| `controllers_sim.yaml` | Applied on top of `controllers.yaml` in the sim: the heading-hold controller drives the diff drive directly because Gazebo has no ESP32 PID for the fuzzy scheduler to tune. |
| `ros_gz_bridge.yaml` | The `ros_gz_bridge` topic list: `/clock`, `/scan_raw` (the raw lidar; the arm is masked out afterwards exactly as on the robot) and `/camera/camera_info`. Images go through `ros_gz_image`; IMUs are not bridged (they come through ros2_control like the real BNO085). |
| `agro_maze_goals.yaml` | Generated by `generate_maze_world.py`: start / goal pairs (short, medium, long, through doors, loops) of the maze, used by the EMRA trial scripts (`agrobot_navigation/scripts/emra`). |

### `worlds/`

| File | What it is |
|---|---|
| `agro_field.sdf` | Default world: crop field, rows along +x from x = 2 m, robot spawns in the headland at the origin; fence and landmarks (shed, tank, crates, tree) give SLAM / AMCL structure. Plants carry `gz-sim-label-system` labels (1 cabbage, 2 tomato plant, 3 carrot). Generated by `generate_field_world.py`. |
| `agro_maze.sdf` | 38.4 x 26.4 m arena with 2.2 m corridors, doors, loops, an open yard and pillars (EMRA controller benchmarks). Its exact occupancy map is `agrobot_navigation/maps/sim/agro_maze.{pgm,yaml}`. Generated by `generate_maze_world.py`. |
| `empty_test.sdf` | Flat ground and a few obstacles for quick controller / sensor checks; also the template for a custom world (needs the Physics / Sensors / Imu systems). |
| `agricultural_row.sdf` | **Crop-scanner world**: textured soil, two raised beds (y = +-0.62 m, 4.4 m long from x = 1) with leafy plants and 14 coloured capsicums (7 per row), 35 % half-occluded; robot at the origin facing +x, the lane along y = 0. |
| `row_deep.sdf` | Harder variant: taller plants (0.40 - 0.62 m), capsicums sit up to 0.10 m inside the canopy instead of on its lane face (a row plane cannot fit them), 5 m beds at y = +-0.70. |
| `row_wavy.sdf` | Harder variant: 0.15 m beds, plants wobble sideways by up to 0.06 m, the left row is angled 2 degrees against the lane. |
| `agricultural_row_map.pgm/.yaml`, `row_deep_map.pgm/.yaml`, `row_wavy_map.pgm/.yaml` | Nav2 occupancy map of each row world (beds + fence + landmarks); map frame = world frame. Used for localization in `sim_validation.launch.py` (`map_name=<share>/worlds/agricultural_row_map`). |
| `ground_truth.yaml`, `row_deep_ground_truth.yaml`, `row_wavy_ground_truth.yaml` | True map-frame position, colour and expected maturity of every capsicum. Scored by `validate_run.py` (recall, precision, 3D RMSE). The unprefixed file belongs to `agricultural_row`. |
| `gt_geometry.yaml`, `row_deep_gt_geometry.yaml`, `row_wavy_gt_geometry.yaml` | Every solid of the world (boxes, cylinders, ellipsoids in world coordinates) for scoring a 3D voxel map: `evaluate_map.py`. |

### `models/`

| Folder | What it is |
|---|---|
| `cabbage/`, `carrot/`, `tomato_plant/` | Plant models (`model.config`, `model.sdf`) placed by `generate_field_world.py`. |
| `agro_textures/` | Procedural PBR textures of the crop-row worlds, `model://agro_textures/...` (`materials/textures/soil.jpg`, `bed_soil.jpg`, `leaf.png`, plus `model.config`, `model.sdf`); written by `generate_row_world.py` (always the same: seed 3). |

### `scripts/` (installed to `lib/agrobot_gazebo`, run with plain `python3`)

| File | What it does |
|---|---|
| `generate_field_world.py` | Writes `worlds/agro_field.sdf`, seeded: `--out`, `--name`, `--rows`, `--plants`, `--row-spacing`, `--plant-spacing`, `--field-start`, `--mix`, `--gap`, `--seed`. Example: `python3 scripts/generate_field_world.py --out worlds/agro_field.sdf --seed 7`. |
| `generate_maze_world.py` | Writes `worlds/agro_maze.sdf`, the exact map in `agrobot_navigation/maps/sim/` and `config/agro_maze_goals.yaml`: `--nx --ny --pitch --loops --door-prob --door-w --pillar-prob --yard-objects --seed --world --map-dir --goals`. Not installed (source tree only). |
| `generate_map_world.py` | Turns a saved real map (yaml + pgm) into walls of a world, to tune Nav2 on the real room: `python3 scripts/generate_map_world.py <map.yaml> --out worlds/<name>.sdf`, prints a good spawn pose; localize on the same map with `map_name:=<name> sim:=true`. |
| `generate_row_world.py` | Writes a crop-row world (seeded, reproducible): the `.sdf`, its Nav2 map, ground truth, solids and the shared textures. `--name` (default `agricultural_row`; other names write `worlds/<name>.sdf`, `<name>_ground_truth.yaml`, `<name>_gt_geometry.yaml`), `--seed`, `--x0 --length --bed-y --bed-width --bed-height --plant-spacing --per-row --occluded --fruit-depth --fruit-z --plant-h --wobble --skew`, `--row-planes-out` (legacy row planes of the default world, default `agrobot_vegetable_scanner/config/row_planes_sim.yaml`). |

### Other

| File | What it is |
|---|---|
| `env-hooks/agrobot_gazebo.dsv` | After sourcing the workspace, `GZ_SIM_RESOURCE_PATH` contains `share/agrobot_gazebo/models` and `.../worlds`, so `gz sim` finds `model://cabbage` etc. |
| `CMakeLists.txt`, `package.xml` | Install `launch config worlds models`, the generators and the env hook. |

## Notes

- The arm position controller in gz_ros2_control uses a per-step P gain (`position_gain` in `agrobot.ros2_control.xacro`); it must stay below 1.
- Rendering uses ogre2. Without a usable GPU run `gui:=false` (headless EGL) or set `LIBGL_ALWAYS_SOFTWARE=1`.
- To stop a sim from a script, kill the process group by PID: a `pkill -f <pattern>` typed in the same command line matches and kills its own shell.
- A custom Nav2 plugin is picked up by the simulation unchanged once it is registered in `agrobot_navigation/config/nav2_params*.yaml`.
- An OpenCV detector can subscribe to `/camera/image_raw` (`rgb8`, `use_sim_time`) and move the camera with `/arm_controller/joint_trajectory`; useful poses (yaw, shoulder, wrist): home `0 0 0`, look at the crop `0 0 0.55`. Avoid a large shoulder+wrist sum: the camera then looks at the chassis.
