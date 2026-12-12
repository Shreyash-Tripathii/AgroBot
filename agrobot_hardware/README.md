# agrobot_hardware

The code that touches the robot's electronics, plus the chainable `ros2_control` controllers that sit between `/cmd_vel`
and the wheels. It contains **two libraries** (built into one package):

| Library | Plugins it provides | Loaded as |
|---|---|---|
| `libagrobot_hardware.so` | `ESP32SystemInterface` (wheels + arm servos over USB serial), `BNO085SensorInterface` (IMU over I2C), `UltrasonicSerialInterface` (3 bumper sonars over a serial line) | `<plugin>agrobot_hardware/...</plugin>` in `agrobot_description/urdf/agrobot.ros2_control.xacro` |
| `libagrobot_controllers.so` | `YawHeadingController` (heading hold on the IMU yaw), `FuzzyGainScheduler` (retunes the wheel PID on the ESP32) | `type: agrobot_hardware/YawHeadingController` and `.../FuzzyGainScheduler` in `agrobot_bringup/config/controllers.yaml` |

It also holds the two microcontroller firmwares (PlatformIO projects). Runs on: the **hardware RPi** (`agrobot-hardware`
service); the controllers also run in the Gazebo simulation (`agrobot_gazebo`), except the fuzzy scheduler (real robot only).

## The drive chain

```
/cmd_vel -> yaw_heading_controller -> fuzzy_gain_scheduler -> agrobot_base_controller (stock diff_drive) -> ESP32SystemInterface -> USB -> ESP32 -> 4 motors
              (IMU yaw hold)           (PID gains, 5 Hz)       (wheel speeds from the track width)         (50 Hz packets)         (50 Hz PID)
```

They hand each other the velocity in the same 50 Hz controller-manager cycle through reference interfaces (no topic hops).

## Build, test, flash

```bash
cd ~/ros2_ws && source /opt/ros/jazzy/setup.bash
colcon build --packages-select agrobot_hardware && colcon test --packages-select agrobot_hardware   # 15 gtests, no hardware needed
# ESP32 motor controller firmware (hardware RPi, USB):
cd agrobot_hardware/firmware && pio run -t upload
# ultrasonic ESP32-C3 firmware (telemetry RPi, USB):
cd agrobot_hardware/firmware_ultrasonic && pio run -t upload && python3 read_ultra.py /dev/ttyACM0   # prints checked readings
```

After the hardware service starts check the chain with `ros2 control list_controllers` (all `active`).
**Park the arm before restarting the hardware service:** on start the arm jumps to home at full servo speed, and when the
ESP32 link drops the servos go limp.

## File reference

### Package root

| File | What it is |
|---|---|
| `agrobot_hardware.xml` | pluginlib registration of the three hardware plugins (`hardware_interface::SystemInterface` / `SensorInterface`). |
| `agrobot_controllers.xml` | pluginlib registration of the two controllers (`controller_interface::ChainableControllerInterface`), names `agrobot_hardware/YawHeadingController`, `agrobot_hardware/FuzzyGainScheduler`. |
| `CMakeLists.txt`, `package.xml` | Build both libraries, export both plugin files, 2 gtests. |

### `include/agrobot_hardware/` and `src/` - hardware plugins

| File | What it does |
|---|---|
| `esp32_system_interface.hpp/.cpp` | The wheel + servo `SystemInterface`. Sends packed 50 Hz packets (`AA 55`, type `0x01` four wheel velocities in rad/s, `0x02` per-wheel PID gains, `0x03` three servo pulse widths in us, Fletcher-16 checksum), reads the ESP32's wheel telemetry (20 B) and 1 Hz diagnostics frame (`AA 56`: uptime, watchdog trips, bad checksums...). Servo frames are sent only after the diagnostics show firmware that understands them, then on change plus a 5 Hz keep-alive. Servos are open loop: the reported joint state is a slew-limited estimate (`max_velocity`), converted to pulses with `zero_pulse_us` / `us_per_rad` from the URDF. Parameters (URDF): `serial_port`, `baud_rate`, per-servo `servo_channel`, `min/max/zero_pulse_us`, `us_per_rad`. |
| `bno085_sensor_interface.hpp/.cpp` | BNO085 IMU over Linux I2C (no Python). A background thread speaks the SHTP protocol and keeps the newest sample, so a slow bus can never stall the control loop. One `<sensor>` per fused output: `game` (gyro + accel, drift-free yaw rate; `imu_game`) and `absolute` (adds the magnetometer; `imu_mag`). Parameters: `i2c_bus` (3), `i2c_address` (0x4A), `reset_gpio` (BCM 4), `game_rate_hz` (100), `mag_rate_hz` (5), `stale_timeout_ms` (250: older data reads NaN). `mock_imu:=true` in the launch feeds fake data for bench tests. |
| `bno085_shtp.hpp/.cpp` | Pure (no I/O) SHTP / SH-2 helpers: packet framing, the few commands sent, decoding of the input reports. Separate so it is unit tested. |
| `ultrasonic_line.hpp` | Parser of the ultrasonic firmware's line `$US,<seq>,<mm1>,<mm2>,<mm3>*<XOR hex>` (no echo = infinity). |
| `ultrasonic_serial_interface.cpp` | The `SensorInterface` for the three bumper sonars. Non-blocking reads of `/dev/ttyULTRA` (the virtual port fed over Ethernet by `socat`, see `agrobot_bringup/service`); reopens the port once a second; readings older than `stale_timeout_s` (0.5) are -1 (= no data), readings beyond `max_range` are published as `max_range` (= nothing within reach). |

### `include/agrobot_controllers/` and `src/` - controllers

| File | What it does |
|---|---|
| `yaw_heading_controller.hpp/.cpp` | Head of the chain. Takes `/cmd_vel` (Twist, `cmd_timeout` 0.5 s), integrates the commanded yaw rate into a target heading and corrects the angular velocity with a PD(+I) loop on the IMU yaw (`kp` 2.2, `kd` 0.15, `ki` 0). `max_heading_error` (0.15 rad) caps how far the target may run ahead, so a stalled turn or a scanner pause cannot wind up; `max_angular_vel` clamps the output. The target follows external pushes while stopped. Without IMU data it stops (`pass_through_without_imu: true` drives open loop). |
| `fuzzy_gain_scheduler.hpp/.cpp` | Middle of the chain. Passes the velocity through to the base controller and every `1/schedule_rate_hz` (5 Hz) boosts each wheel's PID gains from a fuzzy rule on (speed error, error rate): low-pass filtered (`lpf_alpha`), dead-zoned (`gain_deadzone`), only while turning (`turn_threshold`) or when a wheel is far off target (`gate_bypass_error`); limits `kp/ki/kd_min/max`. Its `wheel_separation` must equal the base controller's `wheel_separation x wheel_separation_multiplier` (0.22 x 1.71 = 0.376). |

Parameters of both controllers live in `agrobot_bringup/config/controllers.yaml`.

### `test/`

| File | What it checks |
|---|---|
| `test_bno085_shtp.cpp` | SHTP framing and decoding with canned byte sequences. |
| `test_ultrasonic_line.cpp` | The `$US,...*CS` parser (good lines, corrupt checksums, boot noise, no echo). |

### `firmware/` - ESP32 motor controller (PlatformIO, `esp32dev`)

| File | What it is |
|---|---|
| `platformio.ini` | Board `esp32dev`, Arduino framework, serial monitor at 500000 baud. |
| `src/main.cpp` | 50 Hz wheel PID for four encoder motors (660 ticks/rev) through L298N drivers (20 kHz PWM, dead-band compensation, overspeed guard), the three MG995 servo outputs (GPIO 21, 22, 33), the packet protocol above and a **link watchdog**: no valid packet for 500 ms zeroes the motors and releases the servos. Pin tables are at the top of the file. |

### `firmware_ultrasonic/` - ultrasonic ESP32-C3 (PlatformIO, `esp32-c3-devkitm-1`)

| File | What it is |
|---|---|
| `platformio.ini` | ESP32-C3 board, native USB serial. |
| `src/main.cpp` | Triggers three HC-SR04 one at a time (30 ms slots, 25 ms echo timeout ~4.3 m) and prints `$US,<seq>,<mm1>,<mm2>,<mm3>*<checksum>` at about 11 Hz over USB. |
| `read_ultra.py` | Prints the checked readings of that line from a serial port: `python3 read_ultra.py [port]`. |
| `.gitignore` | Ignores `.pio/`. |

## Gotchas

- The wheel speed for a turn on the spot is `yaw rate x (wheel_separation x multiplier) / 2`; the multiplier (1.71) was measured with the IMU. Re-measure after changing wheels or tyres.
- `controllers.yaml` and this package must be deployed together: the controller `type:` strings are the plugin names in `agrobot_controllers.xml`.
- A servo-LEDC lock once stalled the wheel loop in the firmware (fixed 2026-12-07); keep the firmware and the host interface on the same version.
