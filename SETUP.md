# AgroBot: set everything up from scratch

How to take **one plain Ubuntu PC and two Raspberry Pis with nothing on them** to a working robot: mapping, localization,
navigation, the arm, the 3D voxel map and the crop scanner, plus the simulation on the PC. Follow the parts in order
(1 -> 2 -> 3 -> 4 -> 5 -> 6). Steps that are the same as in a public guide link to it instead of repeating it.
What each package does and every file in it: the `README.md` of the package (index: `README.md` at the repo root).

> **What was and was not verified.** The repository side of this guide (rosdep, build, tests, the generated DDS files,
> the Gazebo simulation) was run on a PC while writing it. On 2026-12-12 the two existing Pis were compared with it (OS,
> groups, I2C overlay, chrony, serial / video devices, services, git remote) and the points that differed were corrected
> below. What was **not** done: a from-scratch install on a blank SD card, and reading `/etc/netplan/99-eth0-static.yaml`
> (root only). Every part ends with a check; if a check fails, fix it before going on.

## 0. Overview

| | PC | Hardware RPi | Telemetry RPi |
|---|---|---|---|
| Role | development, simulation, GPU work: voxel-map building, the vegetable detector, Foxglove Studio | wired to the ESP32 (wheels, arm servos), IMU, arm webcam, ultrasonic bridge; runs ros2_control, MoveIt, EKF | lidar, Foxglove bridge, SLAM / localization / Nav2, the ultrasonic ESP32-C3 |
| OS | Ubuntu **24.04** Desktop | Ubuntu **24.04** Server (arm64) | Ubuntu **24.04** Server (arm64) |
| ROS | `ros-jazzy-desktop` | `ros-jazzy-ros-base` | `ros-jazzy-ros-base` |
| Login / name used in the scripts | your user | `rpi@agro.local` | `rpi2@brain.local` |
| Workspace | `~/ros2_ws` | `~/ros2_ws` | `~/ros2_ws` |
| Repository folder | `~/ros2_ws/src/AgroBot` | `~/ros2_ws/src/Agrobot` | `~/ros2_ws/src/Agrobot` |
| Services | none | `agrobot-hardware`, `ultra-recv` | `agrobot-telemetry`, `ultra-send` |

The user names and host names are only defaults of the scripts (`agrobot_ctl.sh`, `row_scan_split.sh`: override with `HW=` /
`TEL=` / the first argument); use other names if you like, but then use them everywhere.
The folder name of the clone does not matter either, as long as you run `install_service.sh` **from that clone** (the
services point into it; run it again after a re-clone or rename).

**Where things live.** Everything the software creates goes into `~/ros2_ws/data/` (fruit databases, surveys, models, results),
maps into `~/ros2_ws/src/<clone>/agrobot_navigation/maps/`, the CycloneDDS files into `~/ros2_ws/data/dds/`. Nothing is written into your
home folder except ROS's own `~/.ros/log` and the caches of the tools you install (PlatformIO, npm, pip). Outside `ros2_ws`, the set-up itself touches only:
`/etc/default/agrobot`, `/etc/systemd/system/agrobot-*.service`, `/etc/sudoers.d/agrobot-*` (all three written by
`install_service.sh`), `/etc/netplan/`, `/etc/chrony/conf.d/`, `/boot/firmware/config.txt` (I2C), the two `ultra-*.service` units.

### Network plan

| Link | Addresses | Used for |
|---|---|---|
| **Ethernet cable between the two RPis** | telemetry `192.168.50.10`, hardware `192.168.50.11` (/24, no gateway) | the robot's own ROS domain (DDS), the ultrasonic stream (UDP 5760), time sync |
| **Wi-Fi** (RPis and PC on the same network) | DHCP; hostnames `agro.local`, `brain.local` (mDNS) | ssh, Foxglove (`ws://brain.local:8765`), the PC link (ROS domain 77), survey push |

The PC does **not** join the robot's DDS domain: it only talks to the robot through ssh, the Foxglove websocket and the PC link.
If you move to another Wi-Fi network the RPis and the PC get new addresses: re-run `setup_dds.sh` (it takes the new addresses)
and restart the hardware service (4.8).

## 1. Before you start

- Hardware assembled and wired as in `agrobot_hardware/README.md` (pin tables are at the top of `firmware/src/main.cpp`): ESP32
  with four L298N + encoder motors and three servos on a **separate 5-6 V supply** (an MG995 draws over 1 A when stalled; join its
  GND to the ESP32's GND); BNO085 on I2C; USB webcam on the arm; RPLidar A1M8 (USB, on the telemetry RPi); the three HC-SR04 on an
  ESP32-C3 (USB, on the telemetry RPi); the Ethernet cable between the RPis.
- Two microSD cards (32 GB or more), a way to attach a monitor / keyboard to a Pi once (or use the Imager's pre-configuration).
- The trained detector model `capsicum_416.onnx` is **not in git**: copy it from your backup (see 2.7).
- Time: the PC part about 1 hour (plus the first `colcon build`), each RPi about 1.5 hours (the C++ build on a Pi takes minutes).

## 2. The PC

### 2.1 Ubuntu 24.04

Install Ubuntu 24.04 Desktop: <https://ubuntu.com/tutorials/install-ubuntu-desktop>. Then:

```bash
sudo apt update && sudo apt upgrade -y
sudo apt install -y git curl openssh-server avahi-daemon build-essential python3-pip
```
`openssh-server` is needed because the telemetry RPi copies its 3D surveys to the PC by ssh; `avahi-daemon` lets the PC resolve
`agro.local` / `brain.local`. **NVIDIA GPU** (for the voxel-map build and the detector): install the driver, reboot, check
`nvidia-smi`: <https://ubuntu.com/server/docs/nvidia-drivers-installation>.

### 2.2 ROS 2 Jazzy and Gazebo

Install **ROS 2 Jazzy** (desktop) by the official guide: <https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html>
(add the apt source, `sudo apt install ros-jazzy-desktop ros-dev-tools`). Gazebo Harmonic comes with it through `ros-jazzy-ros-gz`
(rosdep installs it in 2.4); background: <https://gazebosim.org/docs/harmonic/ros_installation/>. Tools used below:

```bash
sudo apt install -y python3-colcon-common-extensions python3-rosdep python3-vcstool
sudo rosdep init        # once per machine; "already exists" is fine
rosdep update
```
Guides: colcon <https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Colcon-Tutorial.html>, rosdep
<https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Rosdep.html>.

Use **CycloneDDS** everywhere (the robot's DDS files assume it) and put the ROS environment in every shell:

```bash
sudo apt install -y ros-jazzy-rmw-cyclonedds-cpp
echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc
echo '[ -f ~/ros2_ws/install/setup.bash ] && source ~/ros2_ws/install/setup.bash' >> ~/.bashrc
```
(Do **not** export `RMW_IMPLEMENTATION` / `CYCLONEDDS_URI` / `ROS_DOMAIN_ID` globally on the PC: the simulation uses the default domain
and the PC-link terminals set their own with `pc_link_env.sh`, see 2.6.)

### 2.3 Get the code

```bash
mkdir -p ~/ros2_ws/src ~/ros2_ws/data && touch ~/ros2_ws/data/COLCON_IGNORE      # data/ holds generated files and old clones: colcon must not scan it
cd ~/ros2_ws/src
git clone <your repository URL> AgroBot
vcs import < AgroBot/agrobot.repos          # source dependencies (the RPLidar driver); the PC only needs it to satisfy rosdep
```

### 2.4 Install the dependencies with rosdep

Every dependency of the six packages is declared in their `package.xml`, so one command installs all apt packages (ROS packages,
Gazebo, MoveIt, Nav2, Foxglove bridge, `python3-opencv`, `python3-scipy` ...):

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
```
- `AGROBOT_ROLE`: on the RPis you set `AGROBOT_ROLE=rpi` before this command (see 3.6) to skip the PC-only packages (RViz, Gazebo,
  the Foxglove extension's node/npm). On the PC leave it unset.
- A line `Cannot locate rosdep definition for [sllidar_ros2]` means the `vcs import` above was skipped; it is only needed on the
  telemetry RPi, you can ignore it on the PC (`--skip-keys sllidar_ros2`).
- **Not installed by rosdep (no rosdep key exists):** the Python packages `torch`, `ultralytics` (and `onnxruntime`, optional).
  See 2.5.

### 2.5 Python packages that rosdep cannot install (PC only)

The voxel-map builder needs PyTorch with CUDA, the YOLOE detector needs Ultralytics:

```bash
# PyTorch: pick the CUDA build that matches your driver at https://pytorch.org/get-started/locally/  (pip)
pip install --user --break-system-packages torch torchvision --index-url https://download.pytorch.org/whl/cu124
pip install --user --break-system-packages ultralytics
python3 -c "import torch; print(torch.__version__, torch.cuda.is_available())"     # True
```
`--break-system-packages` is needed on Ubuntu 24.04 (PEP 668) because the ROS nodes run with the system Python; `--user` keeps it in
`~/.local`. **Gotcha:** these wheels install **NumPy 2**, and ROS tools built on `cv_bridge` (for example `cameracalibrator`)
then crash with "compiled using NumPy 1.x": run those tools with `PYTHONNOUSERSITE=1 ros2 run ...` instead of downgrading.
Optional (the old "detector on the RPi" mode, ONNX backend): `pip install --user --break-system-packages onnxruntime`.

### 2.6 Build, DDS file for the PC link, first test

```bash
cd ~/ros2_ws && source /opt/ros/jazzy/setup.bash
colcon build                   # about 5-10 minutes on a PC; add --symlink-install if you will edit Python / config files a lot
source install/setup.bash
colcon test && colcon test-result --verbose        # the `agrobot_bringup` flake8 / pep257 lint failures are known; the rest passes
```
The PC link (camera to the detector, detections back) uses ROS domain 77 over Wi-Fi. Write the PC's DDS file once the hardware
RPi has its Wi-Fi address (4.5 shows how to find it):

```bash
~/ros2_ws/src/AgroBot/agrobot_bringup/service/setup_dds.sh --role pc --hardware-ip <hardware RPi wifi address>   # -> ~/ros2_ws/data/dds/cyclonedds_pc.xml
# in every PC terminal that talks to the robot through the link (the detector):
source ~/ros2_ws/src/AgroBot/agrobot_bringup/config/dds/pc_link_env.sh
```
`cyclonedds_pc.xml` contains domain 77 only, with multicast off, so it needs the `localhost` peer too (the script writes it);
without it two processes on the PC cannot see each other.

**Check (no robot needed):** run the simulation: `ros2 launch agrobot_gazebo sim.launch.py gui:=false`, in a second terminal
`ros2 control list_controllers` (all `active`) and `ros2 topic hz /scan`. Details: `agrobot_gazebo/README.md`.

### 2.7 Detector models

Models live in `~/ros2_ws/data/models/` (outside git):

```bash
mkdir -p ~/ros2_ws/data/models/yoloe-26l
cp <your backup>/capsicum_416.onnx ~/ros2_ws/data/models/            # the trained model; to retrain: agrobot_vegetable_scanner/veg_maturity/cli.py, scripts/prepare_dataset.py, scripts/export_for_rpi.py
cd ~/ros2_ws/data/models/yoloe-26l                                   # YOLOE: download yoloe-26l-seg.pt from https://docs.ultralytics.com/models/yoloe/
```
The first start of the detector with a `.pt` model downloads the `mobileclip*.ts` text encoder into the model's folder (internet needed
once); the detector node runs from that folder. The default model of `detector.launch.py` / `scanner.launch.py` is
`~/ros2_ws/data/models/capsicum_416.onnx`. The simulation needs no model (OpenCV colour detector).

### 2.8 Foxglove Studio and the Arm Planner extension

Install Foxglove Studio from <https://foxglove.dev/download> (the `.deb`). Then, once:

```bash
cd ~/ros2_ws/src/AgroBot/agrobot_bringup/foxglove/extension
npm install && npm run local-install        # installs the "Arm Planner" panel into Foxglove (restart Foxglove)
```
In Foxglove: **Open connection -> Foxglove WebSocket -> `ws://brain.local:8765`** (robot) or `ws://localhost:8765` (simulation with
`foxglove.launch.py sim:=true`), then **Layouts -> Import from file** for the four JSON files in `agrobot_bringup/foxglove/layouts/`.
(The layouts are generated by `agrobot_bringup/scripts/generate_layouts.py`; do not edit the JSON by hand.)

### 2.9 PlatformIO (to flash the two firmwares)

```bash
pip install --user --break-system-packages platformio
curl -fsSL https://raw.githubusercontent.com/platformio/platformio-core/develop/platformio/assets/system/99-platformio-udev.rules | sudo tee /etc/udev/rules.d/99-platformio-udev.rules
sudo udevadm control --reload-rules && sudo usermod -aG dialout $USER      # log out and in again
```
(Guide: <https://docs.platformio.org/en/latest/core/installation/index.html>.) Flashing: 4.3 and 5.3.

### 2.10 SSH keys to the RPis, and the key back to the PC

```bash
ssh-keygen -t ed25519                       # if you have no key yet
ssh-copy-id rpi@agro.local ; ssh-copy-id rpi2@brain.local      # after 3.1-3.2
```
The telemetry RPi pushes finished surveys to the PC by ssh: see 5.5 (its key must be accepted by the PC, and `openssh-server` runs there).

## 3. Both Raspberry Pis (same steps; repeat for each)

### 3.1 Flash Ubuntu Server 24.04

Both Pis of this robot are **Raspberry Pi 4 Model B** (the hardware RPi has 8 GB, the telemetry RPi 4 GB) running **Ubuntu 24.04.5 LTS, aarch64**,
with no swap. Use the Raspberry Pi Imager (<https://www.raspberrypi.com/software/>): *Other general-purpose OS -> Ubuntu -> Ubuntu Server 24.04 LTS (64-bit)*.
In the pre-configuration dialog set: host name (`agro` for the hardware RPi, `brain` for the telemetry RPi), a user (`rpi` / `rpi2`) with
a password, **enable ssh**, and the Wi-Fi network. Background: <https://ubuntu.com/tutorials/how-to-install-ubuntu-on-your-raspberry-pi>.
Boot it, then from the PC: `ssh rpi@agro.local` (or the address from your router).

```bash
sudo apt update && sudo apt upgrade -y && sudo reboot          # first thing, once
sudo apt install -y git avahi-daemon build-essential python3-pip openssh-server htop      # avahi gives <hostname>.local
```

### 3.2 Static address on the cable and time sync

Plug the Ethernet cable between the two Pis. Use the files from `agrobot_bringup/config/system/` (copy them to the Pi first, or after
cloning in 3.4):

```bash
ip -br link                                                          # the Ethernet interface (eth0 on Ubuntu for the Pi)
sudo cp netplan-ethernet-hardware.yaml  /etc/netplan/60-agrobot-ethernet.yaml     # hardware RPi  (192.168.50.11)
# or  sudo cp netplan-ethernet-telemetry.yaml /etc/netplan/60-agrobot-ethernet.yaml   # telemetry RPi (192.168.50.10)
sudo chmod 600 /etc/netplan/60-agrobot-ethernet.yaml && sudo netplan apply
ping -c2 192.168.50.10 ; ping -c2 192.168.50.11                     # from each Pi to the other one
```
The Pis have no battery clock and the field has no internet; TF, scans and camera frames are matched by their stamps, so both must
agree on the time (a few ms). The hardware RPi serves time, the telemetry RPi follows it:

```bash
sudo apt install -y chrony
sudo cp chrony-hardware.conf  /etc/chrony/conf.d/agrobot.conf       # hardware RPi
# or  sudo cp chrony-telemetry.conf /etc/chrony/conf.d/agrobot.conf  # telemetry RPi
sudo systemctl restart chrony && chronyc tracking                  # "System time" offset in milliseconds
```
Netplan guide: <https://netplan.readthedocs.io/>, chrony: <https://chrony-project.org/documentation.html>.
On the existing robot the cable is configured by `/etc/netplan/99-eth0-static.yaml` (same idea as the templates; the Wi-Fi and the other
profiles are NetworkManager profiles, `90-NM-*.yaml`, next to the cloud-init `50-cloud-init.yaml`); `nmcli` shows `eth0` active. Either name works as long as
only one file sets the address. If cloud-init rewrites `/etc/netplan` after a reboot, add `network: {config: disabled}` to
`/etc/cloud/cloud.cfg.d/99-disable-network-config.cfg`. On the existing robot the telemetry RPi's chrony is configured in `/etc/chrony/chrony.conf` itself
(`server 192.168.50.11 iburst minpoll 2 maxpoll 4`, `makestep 1 -1`) and the hardware RPi uses the default Ubuntu pool plus whatever time the Wi-Fi internet gives it; the
`conf.d` templates here also let the hardware RPi serve time **without** internet (`local stratum 8`)

### 3.3 ROS 2 Jazzy (base) and tools

Same guide as 2.2, but the **base** variant (no GUI) and the build tools:

```bash
# ROS apt source + key: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html  (arm64 works the same)
sudo apt install -y ros-jazzy-ros-base ros-dev-tools ros-jazzy-rmw-cyclonedds-cpp python3-colcon-common-extensions python3-rosdep python3-vcstool
sudo rosdep init ; rosdep update
```

### 3.4 Get the code

```bash
mkdir -p ~/ros2_ws/src ~/ros2_ws/data && touch ~/ros2_ws/data/COLCON_IGNORE
cd ~/ros2_ws/src
git clone <your repository URL> Agrobot             # (the services will point into this folder)
vcs import < Agrobot/agrobot.repos                  # sllidar_ros2: needed on the telemetry RPi; harmless on the other
```
**Gotcha:** the RPLidar driver (`sllidar_ros2`, Slamtec) is not in the ROS apt repository; `agrobot.repos` takes its `main` branch.
If a newer version ever breaks the lidar, pin `version:` in `agrobot.repos` to the commit that works.

### 3.5 Build memory

A Pi can run out of memory compiling the C++ plugins. Add swap once, and limit the parallel jobs:

```bash
sudo fallocate -l 2G /swapfile && sudo chmod 600 /swapfile && sudo mkswap /swapfile && sudo swapon /swapfile
echo '/swapfile none swap sw 0 0' | sudo tee -a /etc/fstab
```

### 3.6 Dependencies and build

```bash
cd ~/ros2_ws && source /opt/ros/jazzy/setup.bash
AGROBOT_ROLE=rpi rosdep install --from-paths src --ignore-src -r -y        # skips RViz, Gazebo, node/npm
MAKEFLAGS=-j2 nice colcon build --parallel-workers 2                       # the first build takes several minutes (the EMRA C++ ~3 min)
source install/setup.bash
```
`AGROBOT_ROLE=rpi` is read by the `condition="$AGROBOT_ROLE != 'rpi'"` attributes of the `package.xml` files; without it the Pis would
also install RViz and the Gazebo packages. The simulation package builds fine on a Pi but is useless there.

### 3.7 DDS, environment, services

CycloneDDS file (details of what it contains: `agrobot_bringup/README.md`):

```bash
~/ros2_ws/src/Agrobot/agrobot_bringup/service/setup_dds.sh --role hardware --pc-ip <PC wifi address>      # hardware RPi -> ~/ros2_ws/data/dds/cyclonedds.xml
~/ros2_ws/src/Agrobot/agrobot_bringup/service/setup_dds.sh --role telemetry                                # telemetry RPi
```
The robot domain runs on the Ethernet cable only, with `AllowMulticast spdp` (only discovery is multicast; with `true` every process
received all camera data and the telemetry RPi was overloaded). The hardware RPi's file also holds the domain-77 block over Wi-Fi
(the PC link, only the `domain_bridge` process joins it).

Install the service (needs your password; it writes `/etc/default/agrobot`, the systemd unit and a sudoers rule so the PC can
restart it without a password, and adds you to the `dialout`, `i2c`, `gpio` groups):

```bash
cd ~/ros2_ws/src/Agrobot/agrobot_bringup/service
sudo ./install_service.sh --role hardware        # hardware RPi         (--role telemetry on the telemetry RPi)
sudo nano /etc/default/agrobot                    # see below
sudo reboot                                       # group membership and the services take effect
```
`/etc/default/agrobot` (created with working defaults; every line is read by the service **and** by `agrobot_ctl.sh`):

| Variable | Value |
|---|---|
| `AGROBOT_WS` | the workspace (written for you) |
| `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION`, `CYCLONEDDS_URI` | `0`, `rmw_cyclonedds_cpp`, `file:///home/<user>/ros2_ws/data/dds/cyclonedds.xml`: the same settings on both RPis (a different RMW makes the topics invisible) |
| `HARDWARE_ARGS` (hardware RPi) | e.g. `camera_calibration:=/home/rpi/ros2_ws/src/Agrobot/agrobot_vegetable_scanner/config/camera_c270.yaml` |
| `TELEMETRY_ARGS` (telemetry RPi) | e.g. `stack:=emra` (start the EMRA navigation stack from the Foxglove buttons; `autonomy_args` defaults to `record:=true voxel:=true`) |
| `AGROBOT_PC` (telemetry RPi) | `user@pc-name.local`, where surveys are pushed (5.5) |

For interactive shells on a Pi (running `ros2 ...` by hand) add to `~/.bashrc`: `set -a; . /etc/default/agrobot; set +a`,
`source /opt/ros/jazzy/setup.bash` and `source ~/ros2_ws/install/setup.bash`.

## 4. The hardware RPi (ESP32, IMU, arm, camera)

### 4.1 Serial ports and groups

The ESP32 appears as `/dev/ttyUSB*` or `/dev/ttyACM*`; `hardware.launch.py` finds it (`esp32_port:=auto`: the one whose USB vendor is a known
bridge, CP210x / CH34x / FTDI / Espressif) and links it to `/tmp/esp32`; force a port with `esp32_port:=/dev/ttyUSB1` in `HARDWARE_ARGS`.
You must be in the `dialout` group (done by `install_service.sh`; log in again). No udev rule is needed.

### 4.2 I2C for the BNO085

On this robot the IMU hangs on a **software I2C bus** made with the `i2c-gpio` overlay: SDA = GPIO 23, SCL = GPIO 24, which appears as `/dev/i2c-3`.
`/boot/firmware/config.txt` of the hardware RPi contains:

```
dtparam=i2c_arm=on
dtoverlay=i2c-gpio,bus=3,i2c_gpio_sda=23,i2c_gpio_scl=24,i2c_gpio_delay_us=1
```
```bash
sudo apt install -y i2c-tools
echo i2c-dev | sudo tee /etc/modules-load.d/i2c.conf      # (the existing Pi loads i2c-dev from /etc/modules)
sudo reboot
ls /dev/i2c-*                                  # i2c-3 must exist (i2c-20 / i2c-21 are the HDMI ports)
sudo i2cdetect -y 3                            # the BNO085 answers at 0x4A (0x4B if the address pin is high)
```
(The telemetry RPi has only `dtparam=i2c_arm=on`, `/dev/i2c-1`, and uses no I2C device.) The default bus is **3** and the reset line BCM 4 (`i2c_bus`, `reset_gpio` of the IMU block in `agrobot_description/urdf/agrobot.ros2_control.xacro`; the launch
argument `i2c_bus:=<n>` selects the bus). Put the right bus into `HARDWARE_ARGS` if yours differs (e.g. `i2c_bus:=1`). If the reset pin is not wired
to BCM 4, nothing breaks: the driver logs a warning and falls back to a soft reset. Without a working IMU the heading-hold controller **stops the robot**
(`pass_through_without_imu: false`); for bench tests use `HARDWARE_ARGS="mock_imu:=true"`.

### 4.3 Flash the ESP32 motor firmware

From the PC (or the Pi) with the ESP32 on USB: `cd agrobot_hardware/firmware && pio run -t upload`. Pin tables, the 50 Hz PID, the 500 ms link watchdog and the
protocol are described in `agrobot_hardware/README.md`. Keep the firmware and the host driver on the same version.

### 4.4 Camera

The arm webcam (Logitech C270 in this robot) is `/dev/video0`; `camera_node.py` publishes JPEG frames at 640x360. Install `v4l-utils` (rosdep does) and be in the `video`
group (`sudo usermod -aG video $USER`). Calibrate it once (guide: `agrobot_navigation/README.md`, "Calibrating the camera") and point `camera_calibration:=` at the file
(`HARDWARE_ARGS`). Without calibration the C270 defaults are wrong for 640x360.

### 4.5 Ultrasonic receiver and the PC link

```bash
sudo apt install -y socat
sudo cp ~/ros2_ws/src/Agrobot/agrobot_bringup/service/ultra-recv.service /etc/systemd/system/
sudo systemctl daemon-reload && sudo systemctl enable --now ultra-recv       # creates the virtual port /dev/ttyULTRA
ip -br addr show wlan0                                                       # the Wi-Fi address of this Pi: use it as --hardware-ip on the PC (2.6)
```
`ultra-recv` listens on UDP 5760 on `192.168.50.11` and accepts only `192.168.50.10` (the telemetry RPi); its address is fixed in the unit.
**Gotcha:** do not `cat /dev/ttyULTRA` while the hardware service runs: it steals lines and the topics show -1.

### 4.6 Start and check

```bash
# from the PC
cd ~/ros2_ws/src/AgroBot/agrobot_bringup/service
./agrobot_ctl.sh --role hardware rpi@agro.local status          # service state, last log lines, ros2_control controllers
```
**Check:** all controllers `active` (`joint_state_broadcaster`, `imu_game_broadcaster`, `imu_mag_broadcaster`, `yaw_heading_controller`, `fuzzy_gain_scheduler`,
`agrobot_base_controller`, `arm_controller`, three ultrasonic broadcasters). On the Pi: `ros2 topic hz /imu/data_game` (about 50 Hz),
`ros2 topic echo /ultrasonic/upper --once`, `ros2 topic hz /camera/image_raw/compressed`. Lift the robot off the ground for the first
`ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"`.

### 4.7 Commissioning measurements

- **Track width** (skid-steer): with the robot on a clear floor run `ros2 run agrobot_bringup spin_test.py`; it prints the `wheel_separation_multiplier`
  to put into `agrobot_bringup/config/controllers.yaml` (and `wheel_separation = 0.22 x multiplier` of the `fuzzy_gain_scheduler`); the value on this robot is 1.71.
  Restart the hardware service (park the arm first) and run it again: it should print about 1.00.
- **Camera mount**: `ros2 run agrobot_vegetable_scanner check_camera_mount.py --ahead 0.30 --left 0.0` (guide in `agrobot_navigation/README.md`).
- **Arm direction / zero**: the servo calibration (`*_zero_us`, `*_us_per_rad`, a negative value reverses a joint) is in `agrobot_description/urdf/agrobot_arm_params.xacro`.

### 4.8 When the network changes

The Wi-Fi addresses of the PC and the Pis change with the network. Re-run `setup_dds.sh` (on the hardware RPi with the new `--pc-ip`, on the PC with the new
`--hardware-ip`), then restart the hardware service. Use the `.local` names for ssh; the DDS peers need addresses.

## 5. The telemetry RPi (lidar, Foxglove, navigation, ultrasonic sensors)

### 5.1 Lidar

Plug the RPLidar adapter in: `lidar_manager` / `laser.launch.py` find the port by USB vendor (Silicon Labs CP210x, 10c4) from sysfs without opening any
other port. Build the driver (it is in the workspace after `vcs import`): `colcon build --packages-select sllidar_ros2` (included in 3.6).
**Gotcha:** after a boot or a replug the driver may report `SL_RESULT_OPERATION_TIMEOUT` and there is no `/scan` (so SLAM never publishes `/map`).
Reset the CP210x USB bridge: find it with `grep -l ea60 /sys/bus/usb/devices/*/idProduct`, then as root write its id (for example `1-1.3`) to
`/sys/bus/usb/drivers/usb/unbind`, wait 2 s, write it to `.../bind`; or replug the lidar. Then press **Relaunch** (LiDAR) in Foxglove.

### 5.2 Foxglove bridge

Started by `agrobot-telemetry` on port 8765 (all interfaces); nothing to configure. Connect from the PC (2.8).

### 5.3 Ultrasonic ESP32-C3

Flash from the PC or this Pi with the C3 on USB: `cd agrobot_hardware/firmware_ultrasonic && pio run -t upload`; check the readings with `python3 read_ultra.py /dev/ttyACM0` (sensor
wiring and the line format are in `agrobot_hardware/README.md`). Then the sender:

```bash
sudo apt install -y socat
# edit User=rpi2 in the unit if your user is different
sudo cp ~/ros2_ws/src/Agrobot/agrobot_bringup/service/ultra-send.service /etc/systemd/system/
sudo systemctl daemon-reload && sudo systemctl enable --now ultra-send
```
It sends `/dev/serial/by-id/usb-Espressif_*` as UDP to `192.168.50.11:5760` (the hardware RPi); the pattern needs the C3's native USB (Espressif vendor id), so plug in only one such device.

### 5.4 Services

`sudo ./install_service.sh --role telemetry` (3.7). From the PC: `./agrobot_ctl.sh --role telemetry rpi2@brain.local status` shows the lidar state.

### 5.5 Surveys to the PC

On the **telemetry RPi**: `ssh-keygen -t ed25519 && ssh-copy-id <pcuser>@<pc>.local`, then set `AGROBOT_PC=<pcuser>@<pc>.local` in `/etc/default/agrobot` and restart
the service. The PC needs `openssh-server` (2.1) and `rsync`. A finished mapping run with `record:=true` is pushed to `~/ros2_ws/data/surveys/` on the PC (change with
`AGROBOT_PC_SURVEYS`, relative to the PC's home) and the recording is deleted on the Pi once the copy worked. The log is `<map>_3d/push.log`.

### 5.6 Check

Foxglove connected to `ws://brain.local:8765`, Engineering layout: LiDAR state `running`, `/scan` plotting; press **Mapping** (map appears), drive a little (`teleop`), **Stop**
(the map is saved to `agrobot_navigation/maps/`).

## 6. Using the robot

| What | How |
|---|---|
| Map a field, build its 3D map, localize, navigate | `agrobot_navigation/README.md` (modes, the 3D voxel-map steps, camera calibration) |
| Count vegetables in a row | `agrobot_vegetable_scanner/README.md` ("Run a scan on the real robot") |
| Operate from Foxglove / RViz, arm planner | `agrobot_bringup/docs/telemetry.md` |
| Simulation | `agrobot_gazebo/README.md` |
| Boot behaviour | both services start at boot and restart 3 s after a crash; the PC link starts with the hardware service; the autonomy stack is started from Foxglove (`autonomy_manager`), not at boot |

Order after power-up: wait about 1 minute -> Foxglove connect -> (map exists) **Localization** -> goals.

## 7. Gotchas, all in one place

**Network and DDS**
- All machines of the robot use `rmw_cyclonedds_cpp` and the same `ROS_DOMAIN_ID`; a different RMW on one side makes topics invisible.
- `AllowMulticast` must be `spdp` in the robot domain (`true` overloads the telemetry RPi: ~1.2 cores in DDS threads during a scan).
- The PC file `~/ros2_ws/data/dds/cyclonedds_pc.xml` needs the `localhost` peer (multicast is off), and the Wi-Fi addresses in it / in the hardware RPi's file must be updated when the network changes.
- The PC terminals that use the link need `source .../config/dds/pc_link_env.sh`; do not export domain 77 globally on the PC.
- The simulation can run on the PC at the same time as a real robot on the same Wi-Fi only if its domain differs: `ROS_DOMAIN_ID=88 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=mytest`.

**Services and hardware**
- Re-run `install_service.sh` after a re-clone or rename of the repository folder (the units point into it). Needs your sudo password; `agrobot_ctl.sh` uses a passwordless rule.
- **Park the arm before restarting the hardware service**: it jumps to home at full speed on start, and when the ESP32 link drops (500 ms watchdog) the servos go limp and the arm may sag.
- The servos need their own 5-6 V supply with a common ground; without it the ESP32 brown-outs when they move.
- `controllers.yaml` and the `agrobot_hardware` package belong together (the controller `type:` strings are its plugin names): deploy both in one go.
- The track-width multiplier (`wheel_separation_multiplier`) is only read at start-up; changing it needs a service restart. Turn rates were 2x too low before it was measured (1.71).
- No IMU (or stale for more than 250 ms) = the heading hold stops the robot; check `ros2 topic hz /imu/data_game`.
- Keep `lower_max` / `upper_max` of the ultrasonic blocks in the xacro equal to `max_range` in `controllers.yaml`; -1 on a topic means "no data", the maximum means "nothing in reach".
- Wheels stall below about 0.1 m/s: the EMRA controller raises slow forward commands to `min_drive_speed` (0.1) and caps at 0.2 m/s; a scanner pause is a real stop.

**Software**
- NumPy 2 from pip breaks `cv_bridge` tools: `PYTHONNOUSERSITE=1` (2.5). Jazzy's `image_transport republish` ignores positional arguments: use `-p in_transport:=compressed -p out_transport:=raw` plus a best-effort QoS override (`agrobot_navigation/README.md`).
- `rosdep` cannot install `torch`, `ultralytics`, `onnxruntime` (pip, 2.5) or `sllidar_ros2` (`agrobot.repos`).
- A saved map's yaml has `free_thresh: 0.25`, so `map_server` loads unknown pixels (205) as **free**; changing it was tried and rolled back on request.
- Stop simulation or robot processes by script / explicit PID: a `pkill -f <pattern>` typed in the same command line kills its own shell.
- Without `--symlink-install`, edits to Python scripts and config need a rebuild (`colcon build --packages-select <pkg>`). Autonomy launches pick up new parameters the next time a mode is started.
- After merging or renaming packages, delete the stale `build/<pkg>` and `install/<pkg>` folders; otherwise a plugin can be registered twice.
- The EMRA C++ code needs a few minutes to compile on a Pi: `MAKEFLAGS=-j2 nice colcon build`.
- Everything generated lives in `~/ros2_ws/data/`: back it up before reinstalling (`surveys`, `crop_registry`, `models`). `data/COLCON_IGNORE` (made by the software and by the commands above) stops colcon, which scans the whole workspace folder, from building an old clone kept under `data/legacy/` as a second copy of every package ("duplicate package" error).

## 8. Moving an existing install to this layout

Older installs wrote into the home folder. Move the data (nothing is deleted):

```bash
mkdir -p ~/ros2_ws/data
mv ~/ros2_ws/surveys           ~/ros2_ws/data/surveys            # PC
mv ~/agrobot_crop_registry     ~/ros2_ws/data/crop_registry      # PC and hardware RPi
mv ~/agrobot_models            ~/ros2_ws/data/models             # PC (restart the detector afterwards)
mv ~/agrobot_scan_map          ~/ros2_ws/data/scan_map           # hardware RPi
mv ~/vegetable_live_report.json ~/ros2_ws/data/                  # wherever the detector ran
mv ~/emra_ctrl_results         ~/ros2_ws/data/emra_results       # only if you ran the EMRA trial scripts
mkdir -p ~/ros2_ws/data/dds
mv ~/cyclonedds_pc.xml         ~/ros2_ws/data/dds/               # PC
mv ~/cyclonedds.xml            ~/ros2_ws/data/dds/               # RPis
```
On the **RPis** the DDS file is also named in `/etc/default/agrobot`: after the `mv` run
`sudo sed -i 's|^CYCLONEDDS_URI=.*|CYCLONEDDS_URI=file:///home/<user>/ros2_ws/data/dds/cyclonedds.xml|' /etc/default/agrobot` and restart the service
(park the arm first). Terminals that use the PC link source `agrobot_bringup/config/dds/pc_link_env.sh`, which reads the new place.
Then pull the new code, delete the old `build/` and `install/` folders of the removed packages
(`agrobot_controllers`, `agrobot_emra_*`, `agrobot_moveit_config`, `agrobot_telemetry`) and build. Old clones, backups and paper results you
keep around belong in `~/ros2_ws/data/legacy/`, `backups/` and `emra_paper/` (never in `~/ros2_ws/src/`: colcon would build a second copy of every package).

## 9. Reference: every file the set-up creates outside the repository

| File | Machine | Made by |
|---|---|---|
| `~/ros2_ws/` (`src`, `build`, `install`, `log`, `data`) | all | you / colcon / the software |
| `/etc/default/agrobot` | RPis | `install_service.sh` |
| `/etc/systemd/system/agrobot-hardware.service` or `agrobot-telemetry.service` | RPis | `install_service.sh` |
| `/etc/sudoers.d/agrobot-hardware` or `agrobot-telemetry` | RPis | `install_service.sh` |
| `/etc/systemd/system/ultra-recv.service` (hardware) / `ultra-send.service` (telemetry) | RPis | you (4.5, 5.3) |
| `~/ros2_ws/data/dds/cyclonedds.xml` | RPis | `setup_dds.sh` |
| `~/ros2_ws/data/dds/cyclonedds_pc.xml` | PC | `setup_dds.sh` |
| `/etc/netplan/60-agrobot-ethernet.yaml` | RPis | you (3.2) |
| `/etc/chrony/conf.d/agrobot.conf` | RPis | you (3.2) |
| `/boot/firmware/config.txt` (I2C) and `/etc/modules-load.d/i2c.conf` | hardware RPi | you (4.2) |
| `/tmp/esp32` (link to the ESP32 port), `/dev/ttyULTRA` | hardware RPi | created at run time |
| `~/.ros/log` | all | ROS |
