# AgroBot — workspace guide

(Human-readable docs: `README.md` at the repo root, `SETUP.md` = install everything from scratch (rosdep, DDS files, services, gotchas), and one `README.md` per package, each listing every file of the package. Generated data goes to `<ws>/data/` via `agrobot_navigation/paths.py`, never to $HOME.)

Skid-steer agricultural robot, **ROS 2 Jazzy**, split over two Raspberry Pis. This repo is `~/ros2_ws/src/AgroBot`
(on the PC and on both RPis; the RPis build their own copy).

## Machines and how to connect

| Machine | Login | Hostname | Role |
|---|---|---|---|
| PC (dev) | local | – | development, Gazebo sim, Foxglove Studio, runs `agrobot_ctl.sh` |
| Hardware RPi | `ssh rpi@agro.local` (was 10.208.42.244, now 10.92.71.244) | `agro` | wired to the ESP32 motor controller, IMU, arm; runs ros2_control, EKF, MoveIt |
| Telemetry RPi | `ssh rpi2@brain.local` (was 10.208.42.65, now 10.92.71.65) | `brain` | lidar, Foxglove bridge, autonomy manager (SLAM / Nav2) |

- The Wi-Fi addresses change with the network: use the mDNS names `agro.local` / `brain.local` (or find the address:
  `getent hosts agro.local`). The host keys are the same, only the address changes. The two RPis are also linked by Ethernet
  (.10 / .11).
- SSH keys are already installed from the PC. `sudo` on the RPis needs the user's password (ask the user; it is not
  stored in this repo). `agrobot_ctl.sh` uses a passwordless sudoers rule created by `install_service.sh`.
- All machines must share the same DDS settings (`ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`,
  `CYCLONEDDS_URI`), set in `/etc/default/agrobot` on each RPi. A different RMW on the PC makes topics invisible.
- To run a `ros2` command against the robot from the PC, source ROS + this workspace with the same RMW/domain env.

## Packages

| Package | What it is |
|---|---|
| `agrobot_bringup` | launch files (`hardware`, `telemetry`, `laser`, `pc_link`, `teleop`, `foxglove`, `rviz`), `lidar_manager.py`, EKF / controller / laser-filter configs, `service/` (systemd install + control scripts), and the operator tools (the former `agrobot_telemetry`): Foxglove bridge + `foxglove/layouts` + Arm Planner extension, `telemetry_monitor.py`, `arm_commander.py`, `autonomy_manager.py`, layout generator, RViz config; see `docs/telemetry.md` |
| `agrobot_hardware` | ros2_control plugins: ESP32 serial, BNO085 IMU, ultrasonics (`firmware/`, `firmware_ultrasonic/`: PlatformIO) and the chainable controllers (the former `agrobot_controllers`): yaw heading hold + fuzzy gain scheduler, plugin names `agrobot_hardware/YawHeadingController`, `agrobot_hardware/FuzzyGainScheduler` |
| `agrobot_description` | URDF/xacro (`agrobot.urdf.xacro`, arm, gazebo, ros2_control), meshes, and the MoveIt 2 config for the arm (the former `agrobot_moveit_config`: `config/`, `moveit.launch.py` starts `move_group`; `docs/moveit.md`) |
| `agrobot_navigation` | `autonomy.launch.py` (SLAM / localization + Nav2; `stack:=default|emra`, `autonomy_emra.launch.py` = `stack:=emra`), `frontier_explorer.py`, `global_localizer.py`, `map_autosaver.py`, `agrobot_navigation/maps.py`, `config/` (`nav2_params.yaml` = default DWB + AMCL stack, `nav2_params_emra.yaml` = EMRA stack: Nav2 + EMRA controller + smoother + localizer in one file, SLAM, `sim_speed_overrides.yaml`), `maps/`, and the EMRA C++ parts (the former `agrobot_emra_*` packages, `src/emra_controller`, `src/emra_localization`, `src/emra_smoother`: Nav2 *local controller* plugin (Enhanced Mud Ring Algorithm trajectory optimiser, 20 Hz, `controller:=emra`), the localizer that replaces AMCL + the localization spin, the path smoother); `scripts/emra/` = trial runners and the task scripts `tasks/t0..t8` (sim / HIL / real trials), `docs/emra_*.md`; the 3D voxel map instructions are in its README |
| `agrobot_gazebo` | Gazebo Harmonic sim of the same ros2_control stack (`sim.launch.py`), all worlds (`agro_field`, `agro_maze`, `empty_test` and the crop rows `agricultural_row`, `row_deep`, `row_wavy` with ground truth), models, `generate_field_world.py`, `generate_map_world.py`, `generate_maze_world.py`, `generate_row_world.py` |
| `agrobot_vegetable_scanner` | crop scanner + 3D voxel map (the former `agrobot_voxel_mapping` is merged in: `agrobot_vegetable_scanner/voxel/`). `veg_maturity` detector (runs on the PC over the PC link), `camera_node` (arm webcam, hardware RPi), `canopy_scanner` (sweep + IBVS via moveit_servo), `crop_registry` (locates fruit by ray-casting into the voxel map, SQLite), `row_scan.launch.py`, survey round trip (`survey_push.sh` robot -> PC, `process_survey.py` PC -> robot), `build_voxel_map.py` / `evaluate_map.py` / `voxel_map_server.py`, see its README (the 3D map build, calibration and survey round trip are in the `agrobot_navigation` README) |

## What runs on each RPi (systemd services)

Installed once with `sudo agrobot_bringup/service/install_service.sh --role hardware|telemetry` (run on the RPi).
They start at boot, restart on crash, and read settings from `/etc/default/agrobot` (`AGROBOT_WS`, `ROS_DOMAIN_ID`,
`RMW_IMPLEMENTATION`, `CYCLONEDDS_URI`, `HARDWARE_ARGS`, `TELEMETRY_ARGS`). Edit that file and restart the
service — no rebuild needed.

### `agrobot-hardware` (hardware RPi) = `hardware.launch.py`
- `ros2_control_node` (controller_manager) with the ESP32 hardware interface; serial port auto-detected
- `robot_state_publisher`
- controller spawners: `joint_state_broadcaster`, `imu_game_broadcaster`, `imu_mag_broadcaster`,
  `agrobot_base_controller` + `fuzzy_gain_scheduler` + `yaw_heading_controller` (one chain), `arm_controller`,
  `arm_position_controller` (loaded inactive)
- `ekf_filter_node` (wheel odom + IMU → `/odom`, TF `odom→base_footprint`)
- 3 bumper ultrasonics (`agrobot_hardware/UltrasonicSerialInterface` + `range_sensor_broadcaster`) →
  `/ultrasonic/{left,upper,right}` (`sensor_msgs/Range`). They read `/dev/ttyULTRA`, the virtual port fed by
  `socat` over Ethernet from the ESP32-C3 on the telemetry RPi (system services `ultra-send` / `ultra-recv`,
  UDP 192.168.50.10 → .11:5760; firmware in `agrobot_hardware/firmware_ultrasonic`). Args `use_ultrasonic`,
  `ultrasonic_port`. Both Nav2 stacks use them as `sonar_layer` (`RangeSensorLayer`) in both costmaps. Reach: lower 0.5 m, upper
  0.6 m (`lower_max` / `upper_max` in the ros2_control xacro and `max_range` in `controllers.yaml`, keep equal); a
  range at max means nothing within reach, -1 means no data
- MoveIt `move_group` and `arm_commander` (Foxglove Arm Planner plan/execute services)
- the arm USB webcam (`camera_node.py` → `/camera/image_raw/compressed` + `/camera/camera_info`, cores 2-3) and the
  **PC link** (`pc_link.launch.py`: `domain_bridge` → only the camera goes to the PC's ROS domain `pc_domain` (77),
  only the detections come back; DDS templates `config/dds/`, written by `service/setup_dds.sh`)
- launch args (put in `HARDWARE_ARGS`, e.g. `"use_arm:=false mock_imu:=true"`): `use_arm`, `use_imu`, `mock_imu`,
  `moveit`, `arm_commander`, `use_ekf`, `ekf_params`, `i2c_bus`, `esp32_port`, `port_timeout`, `camera`,
  `camera_device`, `camera_fps`, `camera_calibration`, `pc_link`, `pc_domain`

### `agrobot-telemetry` (telemetry RPi) = `telemetry.launch.py autonomy:=false`
- `lidar_manager` → starts/monitors `sllidar_node` (RPLidar on `/dev/ttyUSB0`) + `scan_to_scan_filter_chain`
  (masks the arm out of `/scan`); a crashed driver waits for the Foxglove Relaunch button
- `foxglove_bridge` (websocket port **8765**, all interfaces)
- `telemetry_monitor`
- `autonomy_manager` — starts/stops `autonomy.launch.py` from Foxglove button services
- launch args via `TELEMETRY_ARGS`: `lidar`, `port`, `address`, `arm_commander`, `monitor`, `stack`,
  `autonomy_args` (default `record:=true voxel:=true`: Foxglove mapping records the 3D survey and pushes it to the PC,
  localization loads its voxel map), `filter_arm`, …
- survey push to the PC: `AGROBOT_PC=user@pc` and `AGROBOT_PC_SURVEYS` (default `ros2_ws/data/surveys`) in
  `/etc/default/agrobot`; needs this RPi's ssh key on the PC and sshd there

## Controlling the services from the PC

```bash
cd ~/ros2_ws/src/AgroBot/agrobot_bringup/service
./agrobot_ctl.sh --role hardware  rpi@agro.local    status|restart|start|stop|logs
./agrobot_ctl.sh --role telemetry rpi2@brain.local  status|restart|start|stop|logs
```
`status` also lists the ros2_control controllers (hardware) or the lidar state (telemetry); `logs` follows
`journalctl`. Directly on an RPi: `journalctl -u agrobot-hardware -f`, `systemctl status agrobot-telemetry`.

## Foxglove (the operator UI)

- Foxglove Studio → **Foxglove WebSocket** → `ws://<telemetry-rpi-ip>:8765`.
- Layouts are in `agrobot_bringup/foxglove/layouts/`, generated by `agrobot_bringup/scripts/generate_layouts.py`
  (re-import the JSON in Foxglove after regenerating; don't hand-edit it).
- Buttons call services: `/autonomy_manager/{start_explore,start_mapping,start_localization,stop}`
  (Trigger), `/lidar_manager/{start,restart,stop}`, `/arm_commander/plan` and execute.
- State topics: `/autonomy_manager/{state,mode,log}`, `/lidar_manager/{status,state,log}`, `/diagnostics`,
  `/telemetry/{cpu_percent,mem_percent,cpu_temp_c}`, `/map`, `/scan`, `/joint_states`.

## Autonomy modes (`ros2 launch agrobot_navigation autonomy.launch.py ...`)

| Argument | What starts |
|---|---|
| `mode:=mapping` | SLAM Toolbox + `map_autosaver` (saves a PGM/YAML pair when the explorer asks and on shutdown) |
| `explore:=true` | SLAM + Nav2 + `frontier_explorer`; saves the map and exits when finished |
| `mode:=localization` (default) | `autonomy.launch.py`: `map_server` + AMCL + `global_localizer` (spins to localize) + Nav2. `autonomy_emra.launch.py` (same modes / args): `map_server` + EMRA localizer, no AMCL, spin only at startup if the first scan is ambiguous |
| `map_name:=X` | name to save (mapping) / load (localization); empty = auto / latest (`maps/latest_map.txt`) |
| `controller:=dwb\|emra` | `autonomy.launch.py`: DWB (default) or the EMRA controller (its parameters are read from `nav2_params_emra.yaml`); `autonomy_emra.launch.py` always uses EMRA |
| `global_localize:=false` `initial_pose:=x,y,yaw` | localization mode without `global_localizer`; fixed AMCL start pose (simulation trials) |
| `record:=true` | mapping: also records the 3D survey (camera, TF, joints, scan, odom) + params into `<map name>_3d/` beside the map; when mapping stops `survey_push.sh` copies map + survey to the PC (and, once that succeeded, deletes the recording on the robot); there `ros2 run agrobot_vegetable_scanner process_survey.py` builds the voxel map of the newest survey and sends it back |
| `sweep:=auto\|true\|false` | mapping: arm holds the camera still facing the row, tilted so the lidar plane is in view (servo + canopy scanner, no detector); the voxel map fuses the lidar returns the camera sees; `auto` = with `record:=true`; not with `explore` |
| `loop_closure:=false` | mapping: slam_toolbox without loop closing (no `map->odom` jumps). With it on (default), `build_voxel_map.py` re-localises a survey against the final map when it finds jumps (`--poses auto`; see the `agrobot_navigation` README) |
| `voxel:=true` | localization: use `<map name>_3d/voxels.npz` as an extra costmap layer + MoveIt boxes; if missing, a red `NO VOXEL LAYER FOUND` banner and the normal EMRA localization |
| `sim:=true` | sim clock, `maps/sim/`, faster limits from `config/sim_speed_overrides.yaml` |

Normally you start these with the Foxglove buttons (`autonomy_manager`), not by hand. Its parameter `stack` chooses
the navigation stack (applied at the next button press): `default` = `autonomy.launch.py` + DWB + AMCL,
`emra` = `autonomy_emra.launch.py` + EMRA controller + EMRA localizer:
`ros2 param set /autonomy_manager stack emra` / `stack default`. Boot default: `TELEMETRY_ARGS="stack:=emra"`. Maps are saved to
`agrobot_navigation/maps/` on the RPi that runs SLAM (the telemetry RPi).
Git only tracks the two arenas used in the paper, `map_20261128_230036` (Env A) and `map_20261128_230950` (Env B).
The robot footprint is the chassis polygon `[[0.1725, 0.1525], [0.1725, -0.1525], [-0.1725, -0.1525], [-0.1725, 0.1525]]`
(chassis + 5 cm per side), no extra `footprint_padding`, in both costmaps of `nav2_params.yaml` and
`nav2_params_emra.yaml`; the EMRA controller and smoother use the same boundary (smoother `safe_radius: 0.23`,
the polygon's half-diagonal).

## Simulation (on the PC)

```bash
ros2 launch agrobot_gazebo sim.launch.py [gui:=false] [world:=agro_field|agro_maze|empty_test|agricultural_row|row_deep|row_wavy] [x:= y:= yaw:=] [moveit:=false]
ros2 launch agrobot_navigation autonomy.launch.py mode:=mapping sim:=true      # or any other mode
ros2 launch agrobot_bringup foxglove.launch.py sim:=true studio:=true          # Foxglove bridge (+ Studio)
ros2 launch agrobot_bringup rviz.launch.py sim:=true                           # RViz window
ros2 run teleop_twist_keyboard teleop_twist_keyboard                           # drive via /cmd_vel
```
`agrobot_gazebo/scripts/generate_field_world.py` builds the crop-field world.
Crop scanner validation (Gazebo + Nav2 + scanner, drives the row and prints recall / RMSE / dedup):
`ros2 launch agrobot_vegetable_scanner sim_validation.launch.py [gui:=false]`. To stop the sim, use a script file; a
`pkill -f <pattern>` typed in the same command line matches and kills its own shell.

## Build and deploy

```bash
cd ~/ros2_ws && source /opt/ros/jazzy/setup.bash
colcon build --packages-select <pkg> && source install/setup.bash
```
The RPis' clones are named `~/ros2_ws/src/Agrobot` (lowercase b, from the GitHub repo name); their systemd units point
there (re-run `install_service.sh` from that folder after a re-clone). Deploy to an RPi: `git pull`, or
`rsync -a --exclude .git --exclude build --exclude install --exclude maps ./AgroBot/ <user@host>:ros2_ws/src/Agrobot/`,
then `colcon build --packages-select <pkg>` on that RPi, then `agrobot_ctl.sh ... restart` for the service that uses
it. Autonomy launches pick up new params the next time a mode is started. Without `--symlink-install`, edits to
Python scripts and config need a rebuild.

## Other tools

- `agrobot_bringup/launch/teleop.launch.py joy:=true|false` — DualShock4 (`joy` + `teleop_twist_joy`) or keyboard.
- `agrobot_vegetable_scanner/launch/row_scan.launch.py row_length:=<m>` — one-command row scan on the telemetry RPi (Nav2 in localization with the voxel map, detector running on the PC: `ROS_DOMAIN_ID=77 ros2 launch agrobot_vegetable_scanner detector.launch.py image_topic:=/camera/image_raw/compressed`): checks the mode, drives the row and back with the scanner on, locates fruit in the voxel map, prints the vegetable count, exits.
- `agrobot_navigation/scripts/emra/tasks/` — runbook scripts for benchmarks and sim / HIL / real trials of the EMRA controller (see `agrobot_navigation/docs/emra_controller.md`).
- `agrobot_hardware/firmware` — ESP32 firmware, build/flash with PlatformIO (`pio run -t upload`).
- `ros2 control list_controllers` — on the hardware RPi, check controller states.

## Known issues / gotchas

- **Lidar `SL_RESULT_OPERATION_TIMEOUT` after boot / replug** → no `/scan`, so SLAM never publishes `/map` and
  Foxglove shows no map. Reset the CP210x USB bridge on the telemetry RPi (it was `1-1.3`; find it with
  `grep -l ea60 /sys/bus/usb/devices/*/idProduct`) by writing its id to
  `/sys/bus/usb/drivers/usb/unbind`, waiting 2 s, then to `.../bind` (as root), or replug the lidar.
  Then press Relaunch (lidar) in Foxglove.
- The saved map yaml uses `free_thresh: 0.25`; `map_server` therefore loads *unknown* pixels (205 → occupancy
  0.196) as **free**. A fix (`free_thresh: 0.196`) was tried and rolled back at the user's request.
- Keep topic/stream names used by the Foxglove layouts unchanged.
- Don't lower control/loop rates or parameters just to save CPU unless asked.
- Don't commit unless asked.
