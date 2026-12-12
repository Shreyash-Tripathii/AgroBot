# agrobot_description

The robot model and the arm's MoveIt 2 configuration. Everything that says *what the robot is* lives here: chassis, wheels,
sensors, the 3-DOF camera arm, the `ros2_control` hardware blocks (which plugin talks to which serial port) and the
MoveIt planning setup. The same xacro is used by the real robot (`agrobot_bringup`), by the simulator (`agrobot_gazebo`)
and by MoveIt, so the three can never drift apart.

Runs on: both RPis (`robot_state_publisher` in `hardware.launch.py`), the PC (Gazebo, RViz). No node of its own except the
MoveIt `move_group` it launches.

## Quick start

```bash
# look at the model without any robot (xacro -> URDF, then check it)
xacro $(ros2 pkg prefix agrobot_description)/share/agrobot_description/urdf/agrobot.urdf.xacro use_arm:=true > /tmp/agrobot.urdf
check_urdf /tmp/agrobot.urdf

# MoveIt (planning only). Normally started for you by hardware.launch.py / sim.launch.py (moveit:=false to skip)
ros2 launch agrobot_description moveit.launch.py [use_sim_time:=true]
```

## Package layout

```
agrobot_description/
├── urdf/        agrobot.urdf.xacro  agrobot_arm.xacro  agrobot_arm_params.xacro  agrobot.ros2_control.xacro  agrobot.gazebo.xacro
├── meshes/      front_bumper.dae  front_bumper.stl
├── config/      agrobot.srdf  kinematics.yaml  joint_limits.yaml  moveit_controllers.yaml  pilz_cartesian_limits.yaml
├── launch/      moveit.launch.py  setup_assistant.launch.py
├── docs/        moveit.md
├── .setup_assistant
├── CMakeLists.txt  package.xml
```

## File reference

### `urdf/`

| File | What it is |
|---|---|
| `agrobot.urdf.xacro` | **The robot.** Chassis (0.245 x 0.205 x 0.075 m), four wheels (radius 0.0325 m, track 0.215 m, wheelbase 0.175 m), RPLidar (`lidar_link`), BNO085 IMU (`imu_link`), front bumper with three ultrasonic frames, and the includes below. Frames: `base_footprint` -> `base_link` -> `chassis_link`, wheels, sensors, arm. Xacro arguments (set by the launch files): `use_ros2_control`, `serial_port` (ESP32, default `/tmp/esp32` = the auto-detected link), `baud_rate`, `use_imu`, `mock_imu`, `i2c_bus`, `use_ultrasonic`, `ultrasonic_port`, `use_arm`, `sim_mode`, `sim_controllers`, `sim_controllers_override`. |
| `agrobot_arm_params.xacro` | **Every tunable number of the arm in one place**: where it is mounted, link lengths (upper 0.080 m, wrist 0.089 m), masses, camera size and mount offset / tilt (`camera_pitch`, `camera_yaw`), joint limits and home poses, the servo calibration (`*_zero_us`, `*_us_per_rad`; a negative `us_per_rad` reverses a joint, as the wrist does). Edit here, not in the other files. |
| `agrobot_arm.xacro` | The arm macros (`arm_segment`, `arm_revolute_joint`, `agrobot_camera_arm`) that turn those numbers into links and joints: `arm_base_link` -> yaw -> `arm_turret_link` -> shoulder pitch -> `arm_upper_link` -> wrist pitch -> `arm_wrist_link` -> `camera_link` -> `camera_optical_frame`. |
| `agrobot.ros2_control.xacro` | The `ros2_control` hardware blocks: ESP32 wheel + servo interface (`agrobot_hardware/ESP32SystemInterface`, wheel PID gains pushed to the ESP32 on activation), BNO085 IMU (`BNO085SensorInterface`, `mock_imu` for bench tests), bumper ultrasonics (`UltrasonicSerialInterface`, reach `lower_max` / `upper_max`, keep equal to `max_range` in `controllers.yaml`), and the Gazebo equivalents (`gz_ros2_control`) used when `sim_mode:=true`. |
| `agrobot.gazebo.xacro` | Simulation only: wheel friction (grippy wheels, slippery chassis) and the simulated sensors (RPLidar as a `gpu_lidar`, two IMUs, the arm camera). They publish with the same frame ids as the hardware, so nothing downstream can tell sim from real. |

### `meshes/`

| File | What it is |
|---|---|
| `front_bumper.dae` | Bumper visual mesh used by the URDF (`package://agrobot_description/meshes/front_bumper.dae`). |
| `front_bumper.stl` | CAD export the `.dae` came from; not referenced by the URDF, kept for printing / editing. |
| `.gitkeep` | Keeps the folder in git. |

### `config/` (MoveIt)

| File | What it is |
|---|---|
| `agrobot.srdf` | MoveIt semantic description: planning group `arm` (`arm_base_link` -> `camera_link`) and the named poses `home` (0 0 0), `look_down` (0 0 0.55), `look_left` (1.2 0 0.2), `look_right` (-1.2 0 0.2), `stowed` (0 -1.4 1.4) as yaw / shoulder / wrist radians. |
| `kinematics.yaml` | `pick_ik` inverse kinematics, position-only (`rotation_scale: 0.0`): dragging the camera marker moves the camera to the point, the orientation follows from the joints. |
| `joint_limits.yaml` | Planner limits: 1.5 rad/s velocity, 6 rad/s^2 acceleration per joint (quick moves look better on these servos than gentle ramps), default scaling 0.5. |
| `moveit_controllers.yaml` | Tells MoveIt to execute through `arm_controller` (`FollowJointTrajectory`), with generous tolerances because the servos are open loop. |
| `pilz_cartesian_limits.yaml` | Limits of the Pilz (LIN / PTP / CIRC) planner. |

### `launch/`

| File | What it does |
|---|---|
| `moveit.launch.py` | Starts `move_group` only (OMPL default planner, Pilz available). Args: `use_sim_time`. Started by `hardware.launch.py` and `sim.launch.py` unless `moveit:=false`. |
| `setup_assistant.launch.py` | Opens the MoveIt Setup Assistant on this package. Safe to open; see `docs/moveit.md` for what not to regenerate. |

### Other

| File | What it is |
|---|---|
| `.setup_assistant` | Tells `MoveItConfigsBuilder("agrobot", package_name="agrobot_description")` which xacro (`urdf/agrobot.urdf.xacro`, args `use_ros2_control:=false use_arm:=true use_imu:=false`) and SRDF to load. Must stay installed (CMake does it). |
| `docs/moveit.md` | MoveIt usage notes: named poses, IK behaviour, limits, which startup warnings are expected, what not to regenerate in the Setup Assistant. |
| `CMakeLists.txt`, `package.xml` | Install `urdf meshes launch config` and `.setup_assistant`; MoveIt packages are exec dependencies. |

## Common changes

| I want to... | Edit |
|---|---|
| Change an arm length, mount position or the camera mount / tilt | `urdf/agrobot_arm_params.xacro`, then rebuild; check the mount with `check_camera_mount.py` (see `agrobot_navigation/README.md`) |
| Reverse a servo or trim its centre | `*_us_per_rad` (sign) / `*_zero_us` in the same file |
| Add a sensor frame | `urdf/agrobot.urdf.xacro`; for the simulator also `urdf/agrobot.gazebo.xacro` |
| Change a MoveIt speed or acceleration cap | `config/joint_limits.yaml` (the Foxglove Arm Planner Speed slider scales these) |
| Add a named arm pose | `config/agrobot.srdf` |

## Interfaces

Provides: the `robot_description` string (through `robot_state_publisher`, started by `agrobot_bringup` / `agrobot_gazebo`),
`/move_group` and its planning services. Uses: `arm_controller`'s `follow_joint_trajectory` action.
Depends on: `xacro`, `moveit_*`, `pick_ik`. Used by: `agrobot_bringup`, `agrobot_gazebo`, `agrobot_vegetable_scanner`.
