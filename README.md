# AgroBot

A skid-steer agricultural robot on **ROS 2 Jazzy**: it maps a crop field, localizes and navigates on the map, builds a 3D
voxel map of the plants with a camera on a 3-DOF arm, and counts / locates ripe vegetables. The software is split over three
machines and six ROS packages.

Hardware: 4 wheel motors + 3 hobby servos on an ESP32, BNO085 IMU (I2C), RPLidar A1M8, a USB webcam on the arm, three
HC-SR04 bumper sonars on an ESP32-C3.

**Setting it up from scratch** (a plain Ubuntu PC and two empty Raspberry Pis): [`SETUP.md`](SETUP.md). Source dependencies that are not in the ROS apt repository: `agrobot.repos`.

## The machines

| Machine | Login | Role |
|---|---|---|
| **PC** (dev) | local | development, Gazebo, Foxglove Studio, RViz, the vegetable detector (GPU), 3D-map building, `agrobot_ctl.sh` |
| **Hardware RPi** | `ssh rpi@agro.local` | wired to the ESP32: ros2_control, controllers, EKF, MoveIt, arm, camera (service `agrobot-hardware`) |
| **Telemetry RPi** | `ssh rpi2@brain.local` | lidar, Foxglove bridge, SLAM / localization / Nav2 (service `agrobot-telemetry`) |

All three share the same DDS settings (`ROS_DOMAIN_ID`, `rmw_cyclonedds_cpp`, `CYCLONEDDS_URI`; set in `/etc/default/agrobot` on
the RPis). The camera and the detections cross to the PC through the PC link (domain 77).

## The six packages

| Package | What it is | Documentation |
|---|---|---|
| [`agrobot_description`](agrobot_description/README.md) | Robot model (URDF/xacro, meshes), the `ros2_control` hardware blocks, and the arm's MoveIt 2 configuration | [README](agrobot_description/README.md), [MoveIt notes](agrobot_description/docs/moveit.md) |
| [`agrobot_hardware`](agrobot_hardware/README.md) | ros2_control plugins for the ESP32, IMU and sonars; the heading-hold and fuzzy gain controllers; the two firmwares | [README](agrobot_hardware/README.md) |
| [`agrobot_navigation`](agrobot_navigation/README.md) | SLAM, localization and Nav2 launch, maps, frontier explorer, the EMRA controller / localizer / smoother, and the **3D voxel map instructions** | [README](agrobot_navigation/README.md), [EMRA controller](agrobot_navigation/docs/emra_controller.md), [EMRA localizer](agrobot_navigation/docs/emra_localization.md) |
| [`agrobot_bringup`](agrobot_bringup/README.md) | Launch files and systemd services of both RPis, controller / EKF configs, the PC link, and the operator tools (Foxglove, RViz, autonomy manager) | [README](agrobot_bringup/README.md), [operator guide](agrobot_bringup/docs/telemetry.md), [services](agrobot_bringup/service/README.md) |
| [`agrobot_gazebo`](agrobot_gazebo/README.md) | Gazebo Harmonic simulation of the same stack, all worlds, the world generators and ground truth | [README](agrobot_gazebo/README.md) |
| [`agrobot_vegetable_scanner`](agrobot_vegetable_scanner/README.md) | Crop scanner (detector, canopy sweep + visual servoing, fruit registry) and the 3D voxel-map builder | [README](agrobot_vegetable_scanner/README.md) |

Dependencies (runtime): `agrobot_bringup` uses description, hardware, navigation and the scanner; the scanner uses navigation and
description; `agrobot_gazebo` uses bringup, description and hardware. There are no cycles.

## I want to ...

| Task | Do this | Where it is explained |
|---|---|---|
| Start / restart the robot | `agrobot_bringup/service/agrobot_ctl.sh --role hardware rpi@agro.local restart` (same for `--role telemetry rpi2@brain.local`) | [bringup](agrobot_bringup/README.md) |
| Operate it | Foxglove Studio -> `ws://<telemetry-rpi>:8765`, import the layouts of `agrobot_bringup/foxglove/layouts/` | [operator guide](agrobot_bringup/docs/telemetry.md) |
| Map a field and build the 3D map | Foxglove **Mapping** (records), then `ros2 run agrobot_vegetable_scanner process_survey.py` on the PC | [navigation: 3D voxel map](agrobot_navigation/README.md) |
| Navigate on the map | Foxglove **Localization**; goals from Foxglove / RViz | [navigation](agrobot_navigation/README.md) |
| Count the vegetables in a row | detector on the PC, then `agrobot_vegetable_scanner/scripts/row_scan_split.sh <row length m>` | [scanner](agrobot_vegetable_scanner/README.md) |
| Plan / move the arm | Foxglove **Arm Planner** panel | [bringup](agrobot_bringup/README.md), [MoveIt notes](agrobot_description/docs/moveit.md) |
| Calibrate the camera or the track width | checkerboard calibration; spin test (wheels vs IMU) | [navigation: calibration](agrobot_navigation/README.md), [hardware](agrobot_hardware/README.md) |
| Run the simulation | `ros2 launch agrobot_gazebo sim.launch.py` (+ `autonomy.launch.py sim:=true`, `foxglove.launch.py sim:=true`) | [gazebo](agrobot_gazebo/README.md) |
| Validate the scanner in simulation | `ros2 launch agrobot_vegetable_scanner sim_validation.launch.py` | [scanner](agrobot_vegetable_scanner/README.md) |
| Flash a firmware | `pio run -t upload` in `agrobot_hardware/firmware` (ESP32) or `firmware_ultrasonic` (ESP32-C3) | [hardware](agrobot_hardware/README.md) |
| Run the EMRA paper experiments | `agrobot_navigation/scripts/emra/tasks/t0..t8` | [EMRA controller](agrobot_navigation/docs/emra_controller.md) |

## Build and deploy

First time on a machine: [`SETUP.md`](SETUP.md) (rosdep, DDS files, services). Afterwards:

```bash
cd ~/ros2_ws && source /opt/ros/jazzy/setup.bash
colcon build --packages-select <pkg> && source install/setup.bash        # PC; colcon test --packages-select <pkg>
```
On an RPi the clone is `~/ros2_ws/src/Agrobot` (lowercase b). Deploy with `git pull` (or `rsync -a --exclude .git --exclude build
--exclude install --exclude maps ./AgroBot/ <user@host>:ros2_ws/src/Agrobot/`), `colcon build` there, then restart the service
with `agrobot_ctl.sh ... restart` (park the arm first). After a package was merged or renamed, delete the old `build/<pkg>` and
`install/<pkg>` folders before building. Autonomy launches pick up new parameters the next time a mode is started.

## More

`CLAUDE.md` is the compact working guide (machines, modes, services, known issues) read by the coding assistant; each package
README above lists **every file of that package** with what it does and how to use it.
