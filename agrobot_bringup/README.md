# agrobot_bringup

Everything that **starts the robot and lets a person operate it**: the launch files and systemd services of the two
Raspberry Pis, the ros2_control / EKF / lidar-filter configuration, the PC link, and the operator tools (Foxglove bridge,
layouts and Arm Planner extension, telemetry monitor, arm commander, autonomy manager, the one RViz window).

| Machine | What runs from this package |
|---|---|
| **Hardware RPi** (`rpi@agro.local`, wired to the ESP32) | service `agrobot-hardware` = `hardware.launch.py`: ros2_control + controllers, EKF, MoveIt `move_group`, arm commander, arm webcam, PC link. Plus the socat service `ultra-recv` (ultrasonic virtual port). |
| **Telemetry RPi** (`rpi2@brain.local`, lidar) | service `agrobot-telemetry` = `telemetry.launch.py autonomy:=false`: lidar manager, Foxglove bridge, telemetry monitor, autonomy manager. Plus the socat service `ultra-send`. |
| **PC** | `agrobot_ctl.sh` (control the services over ssh), `foxglove.launch.py`, `rviz.launch.py`, `teleop.launch.py`, the simulation's Foxglove / RViz. |

## Quick start

```bash
# once per RPi, on the RPi, after colcon build (needs the sudo password):
cd ~/ros2_ws/src/Agrobot/agrobot_bringup/service
sudo ./install_service.sh --role hardware      # or --role telemetry
# from the PC, afterwards:
cd ~/ros2_ws/src/AgroBot/agrobot_bringup/service
./agrobot_ctl.sh --role hardware  rpi@agro.local   status|restart|start|stop|logs
./agrobot_ctl.sh --role telemetry rpi2@brain.local status|restart|start|stop|logs

# operator tools on the PC
ros2 launch agrobot_bringup foxglove.launch.py sim:=true studio:=true     # Foxglove bridge (+ Studio); drop sim:= for the robot
ros2 launch agrobot_bringup rviz.launch.py sim:=true                      # the ONE RViz window
ros2 launch agrobot_bringup teleop.launch.py joy:=true                    # DualShock4 (joy:=false = keyboard)
```
Foxglove Studio -> Foxglove WebSocket -> `ws://<telemetry-rpi>:8765`, then import the layouts (below). Full operator guide:
`docs/telemetry.md`. Service installation details: `service/README.md`. Park the arm before restarting the hardware service.

## Settings file `/etc/default/agrobot` (on each RPi, edit then restart; no rebuild)

| Variable | Meaning |
|---|---|
| `AGROBOT_WS` | workspace, e.g. `/home/rpi/ros2_ws` |
| `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION`, `CYCLONEDDS_URI` | must be identical on every machine (CycloneDDS, `<workspace>/data/dds/cyclonedds.xml`) |
| `HARDWARE_ARGS` | extra `hardware.launch.py` arguments, e.g. `use_arm:=false mock_imu:=true`, `camera_calibration:=<yaml>` |
| `TELEMETRY_ARGS` | extra `telemetry.launch.py` arguments, e.g. `stack:=emra`, `autonomy_args:="record:=true voxel:=true"` |
| `AGROBOT_PC`, `AGROBOT_PC_SURVEYS` | where `survey_push.sh` sends a finished 3D survey (`user@pc`, default folder `ros2_ws/data/surveys`) |

## Package layout

```
agrobot_bringup/
├── launch/      hardware  telemetry  laser  pc_link  foxglove  rviz  teleop
├── scripts/     lidar_manager.py  telemetry_monitor.py  arm_commander.py  autonomy_manager.py  generate_layouts.py  spin_test.py
├── config/      controllers.yaml  ekf.yaml  laser_filter.yaml  pc_link_bridge.yaml  ps4.config.yaml   dds/ (CycloneDDS templates, PC-link env)   system/ (netplan, chrony)
├── service/     install_service.sh  setup_dds.sh  agrobot_ctl.sh  agrobot_env.sh  agrobot_hardware_run.sh  agrobot_telemetry_run.sh
│                agrobot.service.in  ultra-send.service  ultra-recv.service  README.md
├── foxglove/    layouts/ (4 JSON)   extension/ (Arm Planner panel: src/, package.json ...)
├── rviz/        agrobot_telemetry.rviz
├── docs/        telemetry.md
├── CMakeLists.txt  package.xml
```

## File reference

### `launch/`

| File | What it does |
|---|---|
| `hardware.launch.py` | **Single entry point of the hardware RPi.** `robot_state_publisher`, `ros2_control_node` with the ESP32 / IMU / ultrasonic hardware, the controller spawners (`joint_state_broadcaster`, `imu_game_broadcaster`, `imu_mag_broadcaster`, the heading-hold -> fuzzy scheduler -> diff-drive chain, `arm_controller`, `arm_position_controller` inactive, three range broadcasters), `ekf_filter_node`, MoveIt `move_group` (`agrobot_description`), `arm_commander`, the arm webcam (`agrobot_vegetable_scanner camera_node.py`) and `pc_link.launch.py`. The ESP32 serial port is auto-detected (`esp32_port:=auto` scans `/dev/ttyUSB*`/`ttyACM*` for a known bridge vendor and links it to `/tmp/esp32`). Arguments: `use_arm`, `use_imu`, `mock_imu`, `use_ultrasonic`, `ultrasonic_port`, `moveit`, `arm_commander`, `use_ekf`, `ekf_params`, `i2c_bus`, `esp32_port`, `port_timeout`, `camera`, `camera_device`, `camera_width`, `camera_height`, `camera_fps`, `camera_calibration`, `camera_v4l2_ctls`, `camera_cpus`, `pc_link`, `pc_domain`. Exits with a message if no ESP32 is found. |
| `telemetry.launch.py` | **Single entry point of the telemetry RPi.** `lidar_manager` (starts / watches `laser.launch.py`), `foxglove_bridge`, `telemetry_monitor`, `arm_commander` (off by default: it lives on the hardware RPi), `autonomy_manager`; with `autonomy:=true` it also starts `agrobot_navigation autonomy*.launch.py` directly (`mode:=explore\|mapping\|localization`, `map_name`, `autonomy_args`). Arguments: `lidar`, `port` (8765), `address`, `arm_commander`, `monitor`, `stack:=default\|emra` (which navigation stack the Foxglove buttons start), `autonomy_args` (default `record:=true voxel:=true`), `autonomy`, `mode`, `map_name`. |
| `laser.launch.py` | RPLidar A1M8 driver (`sllidar_ros2`) plus the arm-masking filter chain `/scan_raw` -> `/scan`. Finds the port by USB vendor (Silicon Labs CP210x) from sysfs without opening anything. Arguments: `serial_baudrate` (115200), `frame_id` (`lidar_link`), `inverted`, `detect_timeout`, `filter_arm`. Normally started by `lidar_manager`, not by hand. |
| `pc_link.launch.py` | `domain_bridge` between the robot's ROS domain and the PC's (`pc_domain`, 77) for the topics in `config/pc_link_bridge.yaml`. Started by `hardware.launch.py` (`pc_link:=true`); alone: `ros2 launch agrobot_bringup pc_link.launch.py [robot_domain:=0] [pc_domain:=77]`. |
| `foxglove.launch.py` | Foxglove bridge + telemetry monitor + arm commander + autonomy manager on one machine (the PC in simulation, or any machine in the robot's domain). Arguments: `sim`, `port`, `address`, `monitor`, `temp_warn_c` (80), `temp_error_c` (90), `arm_commander`, `autonomy_manager`, `autonomy_args`, `stack`, `studio` (open Foxglove Studio). |
| `rviz.launch.py` | The one RViz window for sim and robot (formerly `agrobot_telemetry telemetry.launch.py`): map, scan, costmaps, plans, arm camera, robot + arm, the Nav2 panel and MoveIt MotionPlanning. Arguments: `sim`, `voxel_view` (also show the 3D voxel map displays). View-only: the robot side runs everything else. |
| `teleop.launch.py` | `joy` + `teleop_twist_joy` with `config/ps4.config.yaml` (`joy:=true`, `joy_device_id`) or keyboard teleop in an `xterm` (`joy:=false`, `keyboard_prefix`). Publishes plain `Twist` on `/cmd_vel` (the heading controller's `input_stamped: false`). |

### `scripts/` (installed to `lib/agrobot_bringup`; run through the launch files)

| File | What it does | Interfaces |
|---|---|---|
| `lidar_manager.py` | Starts / stops / restarts `laser.launch.py` on request and shows its output; a crashed driver waits for the Relaunch button instead of looping. | `/lidar_manager/{start,stop,restart}` (Trigger); `/lidar_manager/{state,status}` (String: starting\|running\|stopped\|crashed); `/lidar_manager/log` (Log, last 500 lines); `/diagnostics` "LiDAR driver" |
| `telemetry_monitor.py` | Per-computer system monitor (CPU, memory, temperature, Raspberry Pi throttle / under-voltage flags) and, with `controllers:=true`, controller_manager health. | `/telemetry/{cpu_percent,mem_percent,cpu_temp_c}` (1 Hz), `/diagnostics` "System (<host>)", "Controllers", "Hardware" |
| `arm_commander.py` | MoveIt plan / execute as plain services, because Foxglove can call services but not actions. Plans through `/plan_kinematic_path`, remembers the trajectory, runs it through `/execute_trajectory`. | `/arm_commander/plan` (GetMotionPlan), `/arm_commander/execute`, `/arm_commander/stop` (Trigger), `/arm_commander/status` (idle\|planning\|planned\|executing\|succeeded\|failed) |
| `autonomy_manager.py` | Starts, switches and stops `agrobot_navigation`'s autonomy launch from service calls (Foxglove buttons) and reports what happens inside it. Parameters: `stack` (`default`\|`emra`, applied at the next button press), `sim`, `map_name`, `extra_args`. A `start_*` while another mode runs shuts that mode down first (mapping saves its map). | `/autonomy_manager/{start_explore,start_mapping,start_localization,stop}` (Trigger); `/autonomy_manager/{state,mode,log}`; `/diagnostics` entries "Autonomy launch" per node and the lifecycle state of every Nav2 node |
| `spin_test.py` | Commissioning tool: spins the robot on the spot at 1.0 and 1.5 rad/s in both directions and compares the wheel-odometry yaw with the IMU yaw; prints the `wheel_separation_multiplier` to use (measured 1.71 on this robot). `ros2 run agrobot_bringup spin_test.py [current multiplier]`, robot on a clear spot. | `/cmd_vel` out; reads `/imu/data_game`, `/agrobot_base_controller/odom` |
| `generate_layouts.py` | Generates the Foxglove layouts `foxglove/layouts/*.json` (never edit them by hand). `--check` verifies every message path against the ROS message definitions, `--check --live` also compares with the running graph. | writes the four JSON files |

### `config/`

| File | What it is |
|---|---|
| `controllers.yaml` | controller_manager and all controller parameters: the diff-drive base controller (`wheel_separation` 0.22 x `wheel_separation_multiplier` 1.71 measured with the IMU, wheel radius 0.0325 m, 50 Hz odom, no TF because the EKF owns it), the `yaw_heading_controller` (`kp` 2.2, `kd` 0.15, `max_heading_error` 0.15), the `fuzzy_gain_scheduler`, the IMU broadcasters (game 50 Hz, mag 5 Hz), three ultrasonic range broadcasters (`max_range` 0.5 / 0.6 m, keep equal to the URDF `lower_max` / `upper_max`), `arm_controller` and `arm_position_controller`. |
| `ekf.yaml` | `robot_localization` EKF, 50 Hz, 2D: wheel-odometry velocity (`/agrobot_base_controller/odom`) + BNO085 game yaw and yaw rate (`/imu/data_game`, relative to the start). Owns TF `odom -> base_footprint` and publishes `/odometry/filtered`. |
| `laser_filter.yaml` | The box filter that removes the camera arm from `/scan_raw`. Keep in sync with the arm geometry in `agrobot_description` (box `min_x -0.19`, `max_x 0.035` in `base_link`). |
| `pc_link_bridge.yaml` | The only topics that cross the PC link: `/camera/image_raw/compressed` and `/camera/camera_info` to the PC (best effort, depth 1), the detections and the frames they were made on back. |
| `dds/cyclonedds_robot.xml.in`, `dds/pc_link_domain.xml.in` | Templates of `<workspace>/data/dds/cyclonedds.xml` on the RPis: robot domain on the Ethernet cable (`AllowMulticast spdp`) and, on the hardware RPi only, the PC-link domain 77 over Wi-Fi. |
| `dds/cyclonedds_pc.xml.in`, `dds/pc_link_env.sh` | The PC side: `<workspace>/data/dds/cyclonedds_pc.xml` (domain 77, peers `localhost` + the hardware RPi) and the script to `source` in every PC terminal that uses the PC link. All three are filled in by `service/setup_dds.sh`. |
| `system/*` | Machine set-up files copied to `/etc` by hand (see `SETUP.md`): static Ethernet addresses of the cable between the RPis (`netplan-ethernet-hardware.yaml` 192.168.50.11, `netplan-ethernet-telemetry.yaml` 192.168.50.10) and the time sync (`chrony-hardware.conf` serves time, `chrony-telemetry.conf` follows it). |
| `ps4.config.yaml` | DualShock4 mapping for `teleop_twist_joy`; L1 is the deadman button. Verify the indices with `ros2 topic echo /joy`. |

### `service/` (systemd)

| File | What it does |
|---|---|
| `install_service.sh` | Run **on the RPi** once: `sudo ./install_service.sh --role hardware\|telemetry [--user NAME] [--dry-run]`. Writes the unit from `agrobot.service.in`, creates `/etc/default/agrobot`, enables the service (starts at boot, restarts 3 s after a crash) and installs a sudoers rule so `agrobot_ctl.sh` works without a password. Re-run it after a re-clone. |
| `agrobot.service.in` | Unit template (`@DESC@ @USER@ @WS@ @RUN@`). |
| `agrobot_env.sh` | Sourced by the services and by the control script: loads `/etc/default/agrobot`, ROS and the workspace, so every shell sees the same environment. |
| `agrobot_hardware_run.sh` | `ExecStart` of `agrobot-hardware`: environment + `hardware.launch.py ${HARDWARE_ARGS}`. |
| `agrobot_telemetry_run.sh` | `ExecStart` of `agrobot-telemetry`: environment + `telemetry.launch.py ${TELEMETRY_ARGS} autonomy:=false`. |
| `setup_dds.sh` | Writes this machine's CycloneDDS file from the templates in `config/dds/` (`--role hardware --pc-ip <ip>`, `--role telemetry`, `--role pc --hardware-ip <ip>`; detects the interface names; keeps a backup). |
| `agrobot_ctl.sh` | Run **on the PC**: `./agrobot_ctl.sh [--role hardware\|telemetry] <user@host> [status\|restart\|start\|stop\|logs]`; `status` also lists the controllers (hardware) or the lidar state (telemetry). |
| `ultra-send.service` | Telemetry RPi: `socat` sends the ESP32-C3's ultrasonic lines from USB over the Ethernet link (UDP 192.168.50.10 -> .11:5760). Install: copy to `/etc/systemd/system`, `systemctl enable --now ultra-send`. |
| `ultra-recv.service` | Hardware RPi: `socat` turns those UDP lines into the virtual serial port `/dev/ttyULTRA` that `UltrasonicSerialInterface` reads. |
| `README.md` | Step-by-step service installation for both roles. |

### `foxglove/`

| File | What it is |
|---|---|
| `layouts/agrobot_mission_control.json` | Dashboard: 3D scene (map, robot, voxel cloud), camera image, 2 plots, drive pad (Teleop), health summary and the Arm Planner panel. |
| `layouts/agrobot_engineering.json` | Tuning and service: 4 plots, TF tree, 3D scene, diagnostics detail, an indicator, 7 service buttons (LiDAR Start / Restart / Stop and the four autonomy buttons) and the ROS log. |
| `layouts/agrobot_autonomy.json` | Autonomy: 3D scene (map, plan, costmaps, voxel cloud), drive pad, 2 plots, state indicators, health summaries, the ROS log and the 4 buttons Explore / Mapping / Localization / Stop (`/autonomy_manager/*`). |
| `layouts/agrobot_crop_scanner.json` | Crop scanner: 3D scene, 2 camera images (`/scanner/debug_image/compressed`, `/vegetable_maturity/image/compressed`), 2 plots, the scanner state indicator, the registry stats (`/registry/stats`) and the ROS log. |
| `extension/` | The custom **Arm Planner** panel (three.js): the arm model, a draggable goal, preset poses, Plan / Execute through `arm_commander`, the voxel cloud. `src/index.ts` registers the panel, `src/panel.ts` is its logic (state, services, IK), `src/scene.ts` the 3D scene (URDF loader, goal ghost, voxel cubes). Also `package.json`, `package-lock.json`, `tsconfig.json`, `README.md`, `CHANGELOG.md`, `.gitignore` (ignores `dist/`, `node_modules/`, `*.foxe`, `*.tsbuildinfo`). Build and install: `cd agrobot_bringup/foxglove/extension && npm install && npm run local-install` (see its README). |

### Other

| File | What it is |
|---|---|
| `rviz/agrobot_telemetry.rviz` | The RViz configuration loaded by `rviz.launch.py` (the voxel displays are added when `voxel_view:=true`). |
| `docs/telemetry.md` | Operator guide: Foxglove panels and buttons, LiDAR control, the Arm Planner, RViz displays, tips. |
| `CMakeLists.txt`, `package.xml` | Install `launch config rviz`, the Foxglove layouts and extension sources, and the six scripts. |

## Gotchas

- `controllers.yaml`' controller `type:` strings are the plugin names of `agrobot_hardware`: update both together.
- The fuzzy scheduler's `wheel_separation` must equal the base controller's `wheel_separation x multiplier`.
- Changing the track-width multiplier is only read at start-up: restart the hardware service (arm parked).
- Regenerate the layouts with `scripts/generate_layouts.py` and re-import them in Foxglove; keep topic names stable.
- A hardware service restart snaps the arm to home at full speed.
