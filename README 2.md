# MockBOTQ-Robot

ROS 2 Lyrical base controller for a 4WD skid-steer robot on the Arduino VENTUNO Q.
The STM32H5 does wheel speed control and the safety stops; the Linux side does kinematics,
odometry, sensor topics and teleop.

## File tree

```
MockBOTQ-Robot/
├── README.md
├── run.sh                          flash + build + launch
├── MockBOTQ-Robot.code-workspace
├── .gitignore
├── .vscode/
│   └── tasks.json
├── q_ros_base/                     ── STM32H5 (MCU) ──
│   ├── .gitignore
│   ├── libs/                       run.sh clones Arduino_RouterBridge_ROS here
│   └── sketch/
│       ├── sketch.ino              control loop, safety stops, ROS topics
│       ├── sketch.yaml             arduino-cli profile
│       ├── mockbotq_config.h       ALL pins and parameters (sketch and ROS read this)
│       ├── encoder.h  motor.h      Encoder and Motor classes
│       ├── pid.h  kinematics.h     PID and Kinematics classes
│       ├── milestone.h             bring-up stage 1-4
│       ├── icm20948.h              IMU driver (I2C 0x69)
│       └── ina237.h                current/voltage driver (I2C 0x40)
├── ros_ws/                         ── Linux (MPU) ──
│   ├── .gitignore
│   └── src/
│       ├── .gitignore
│       ├── mockbotq_hardware/      ros2_control battery sensor (C++)
│       │   ├── package.xml
│       │   ├── CMakeLists.txt
│       │   ├── mockbotq_hardware.xml
│       │   ├── config/
│       │   │   ├── battery.urdf    sensor interfaces, 0% and 100% voltages
│       │   │   └── controllers.yaml  battery_state_broadcaster
│       │   └── src/
│       │       └── battery_sensor.cpp
│       └── mockbotq_bringup/
│           ├── package.xml
│           ├── setup.py
│           ├── setup.cfg
│           ├── resource/
│           │   └── mockbotq_bringup
│           ├── launch/
│           │   └── base.launch.py
│           ├── config/
│           │   ├── ekf.yaml        robot_localization
│           │   ├── twist_mux.yaml  safety > joystick > keyboard > nav
│           │   ├── teleop_f710.yaml
│           │   └── oak.yaml        OAK-D spatial detection
│           ├── mockbotq_bringup/
│           │   ├── __init__.py
│           │   ├── config.py            reads mockbotq_config.h
│           │   ├── base_controller.py   /cmd_vel -> wheels, ticks -> odometry
│           │   ├── imu_node.py          /imu/data_raw, /imu/data
│           │   ├── ultrasonic_node.py   /ultrasonic/range
│           │   ├── power_node.py        /current, /voltage, overcurrent stop
│           │   ├── distance_test.py     odometry travel test
│           │   ├── kinematics.py
│           │   └── telemetry.py         MCU packet layout
│           └── test/
│               └── test_logic.py
└── service/
    ├── install.sh                  start at boot (run on the robot)
    ├── install_udev.sh             gives the LD19 the name /dev/ld19
    └── robotctl.sh                 start/stop/restart over SSH (run on the desktop)
```

## Data flow

```
 joystick ──/joy_vel──┐
 keyboard ──/key_vel──┤
 nav      ──/nav_vel──┼─> twist_mux ──/cmd_vel──> base_controller ──/mcu/cmd──┐
 power_node ─/safety_vel┘  (safety wins)                                      │
                                                                  arduino_proxy
                                                                              │
                                                                        STM32H5
                                                                              │
                                  /mcu/telemetry (50 Hz) <── arduino_proxy <──┘
                                           │
          ┌──────────────┬─────────────────┼──────────────────┐
   base_controller    imu_node      ultrasonic_node       power_node
   /odom/unfiltered   /imu/data     /ultrasonic/range     /current  /voltage
   /joint_states      /imu/data_raw                       /battery_state
          └──────┬───────┘
          ekf_filter_node ──> /odometry/filtered, tf odom -> base_link
```

A RouterBridge RPC message is limited to 256 bytes, too small for `sensor_msgs/Imu`, so the MCU
sends one compact `Float64MultiArray` and the Python nodes build the standard messages.

## Changing a parameter

Pins, geometry, PID gains, limits, safety thresholds, battery voltages, sensor positions and the
LD19 port are all in one file: `q_ros_base/sketch/mockbotq_config.h`.

| You changed | Then run |
|---|---|
| Pins, inversion, PID, MCU limits or safety values | `./run.sh` (reflashes the MCU) |
| Values only ROS uses (lidar port, sensor positions, max velocities) | `./run.sh --skip-flash` |
| A value both use (wheel size, counts per rev, battery, timeouts) | `./run.sh` |

Keep each value as `#define NAME value` on one line. Settings for third-party nodes (EKF,
twist_mux, joystick, OAK-D) stay in their own files in `mockbotq_bringup/config/`.

## Wiring

| Function | Pins |
|---|---|
| M1 front left: PWM / DIR | D3 / D4 |
| M2 front right: PWM / DIR | D11 / D12 |
| M3 rear left: PWM / DIR | D5 / D8 |
| M4 rear right: PWM / DIR | D6 / D7 |
| M1 encoder A / B | D14 / D15 |
| M2 encoder A / B | D16 / D17 |
| M3 encoder A / B | D9 / D13 |
| M4 encoder A / B | D0 / D1 |
| HC-SR04 Trig / Echo | D2 / D10. **Echo is 5 V: use a divider (1k / 2k).** |
| Battery voltage | INA237 bus voltage (same sensor as current) |
| ICM-20948 (0x69), INA237 (0x40) | SDA D21, SCL D20, 100 kHz, 3.3 V logic |

- The INA237 shunt goes in series in the **positive lead from the battery to the DRI0039 motor
  supply**, with a common ground. Set `INA_SHUNT_OHMS` in `mockbotq_config.h` to your board's shunt
  (0.015 on the Adafruit 6340).
- Fit 10k pull-downs on D3, D11, D5, D6. The pins float before the sketch starts running.
- Check that the encoder outputs are 3.3 V before connecting them.

## First run (on the VENTUNO Q)

ROS 2 Lyrical from Debian is used as installed. Once:

```bash
sudo apt install ros-lyrical-robot-localization ros-lyrical-twist-mux \
                 ros-lyrical-teleop-twist-joy ros-lyrical-joy \
                 ros-lyrical-ros2-control ros-lyrical-ros2-controllers \
                 ros-lyrical-robot-state-publisher
sudo usermod -aG arduino-router $USER      # then log out and in

# LD19 driver (optional; skipped by the launch file if absent)
git clone https://github.com/ldrobotSensorTeam/ldlidar_stl_ros2 ros_ws/src/ldlidar_stl_ros2
```

With the LD19 plugged in, give it its permanent name (once). The launch file opens `/dev/ld19`:

```bash
./service/install_udev.sh                 # or: ./service/install_udev.sh /dev/ttyUSB1
ls -l /dev/ld19                           # should point at the lidar's ttyUSB
```

If another adapter has the same USB IDs and serial, plug the lidar into its permanent socket and
use `./service/install_udev.sh --by-port /dev/ttyUSB0`.

The OAK-D is started if `depthai_ros_driver` is installed. Then:

```bash
./run.sh --milestone 1
```

## Testing, one milestone at a time

Run the checks in a second terminal after `source /opt/ros/lyrical/setup.bash`.
Keep the same `ROS_DOMAIN_ID` in every terminal and on the desktop.
Keyboard driving, used below:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/key_vel
```

### 1. Data flow, no hardware: `./run.sh --milestone 1`

Encoders, IMU, current and voltage are faked. Motor outputs stay off.

| Do | Expect |
|---|---|
| `ros2 topic hz /mcu/telemetry` | roughly 40-50 Hz |
| `ros2 topic echo /voltage` | 12.0 |
| Drive with the keyboard (press `z` until speed is about 0.25) | LED solid, `/odom/unfiltered` x increases, `/current` rises |
| Stop pressing keys | LED back to a blip within about 0.3 s |
| Drive with `/cmd_vel` at 0.5 m/s for 1 s (command below) | fake current passes 5.5 A: OVERCURRENT in the log, `/cmd_vel` held at zero |
| `ros2 service call /reset_overcurrent std_srvs/srv/Trigger` | "overcurrent cleared" |
| `pkill -f arduino_proxy` | it respawns, the MCU resets itself, telemetry returns |

```bash
ros2 topic pub -r 10 /key_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}"   # Ctrl-C to stop
```

### 2. Encoders: `./run.sh --milestone 2`

Motors still off. The ultrasonic sensor is now live.

1. `ros2 topic echo /joint_states`. Roll each wheel forward by hand: its position must increase.
   If it decreases, flip that wheel's `MOTORn_ENCODER_INV` in `mockbotq_config.h`.
2. Turn one wheel exactly 10 turns. Position should change by 62.8 rad. If not, correct that
   wheel's `COUNTS_PER_REVn` in `mockbotq_config.h`. (Your spec lists both 1100 and 550, so do
   check this.)
3. `ros2 topic echo /ultrasonic/range` and move your hand in front of the sensor.

### 3. IMU and INA237: `./run.sh --milestone 3`

1. Keep the robot still for 3 s. `imu_node` logs the gyro bias, then `/imu/data` starts.
2. Rotate the robot left by hand: `angular_velocity.z` must be positive.
3. `ros2 topic echo /current` and `/voltage`: compare with a multimeter, with a known load
   through the shunt. A negative current means VIN+ and VIN- are swapped.
4. `ros2 topic echo /odometry/filtered` should be publishing.

### 4. Motors: `./run.sh --milestone 4`

**Wheels off the ground for steps 1-5, with a way to cut motor power in reach.**

1. Press `i` gently (lower the speed with `z` first): all four wheels turn forward. If one turns
   backward, flip its `MOTORn_INV` in `mockbotq_config.h`.
2. Release the keys: wheels stop within about 0.3 s.
3. Hold a hand within 20 cm of the sensor: forward is refused, reverse and turning still work.
4. Unplug the INA237's SDA: the motors will not run.
5. **Test the cutoff before trusting it.** Temporarily set `#define OVERCURRENT_A 1.0` (or just above
   zero-load current), reflash, drive and load the wheels. It must trip, stay off, and only come
   back after `/reset_overcurrent`. Then choose the real value (see below).
6. On the floor: `ros2 run mockbotq_bringup distance_test` and compare with a tape measure.
7. Turn in place 360 degrees and adjust `WHEEL_SEPARATION_MULTIPLIER` in `mockbotq_config.h` until the
   odometry yaw agrees.

## Safety behavior

| Condition | Where | Result | Clears |
|---|---|---|---|
| No command for 300 ms | MCU and Linux | motors off | next command |
| Current >= 5.5 A for 200 ms | MCU | motors off, `/cmd_vel` held at zero | `/reset_overcurrent`, below 1 A (or an MCU reset) |
| INA237 silent for 200 ms (milestone 4) | MCU | motors off | readings return |
| Obstacle < 20 cm, or ultrasonic silent | MCU | no forward motion | path clear beyond 25 cm |
| Wheel driven but encoder not following, 250 ms | MCU | motors off, `/cmd_vel` held at zero | `/reset_overcurrent` |
| Voltage < 10 V for 3 s | MCU | motors off | MCU reset |
| Link to ROS lost for 2 s | MCU | motors off, MCU resets when the proxy is back | automatic |

These are software stops. They do not replace a fuse in the battery lead or a power switch.

### Choosing the current threshold

With about 1.2 A per running motor and 3.5 A per stalled motor, four running motors draw up to
4.8 A and one stalled plus three running about 7.1 A at full PWM (less at `MAX_DUTY = 0.80`, so a
single stall may not reach 5.5 A; the per-wheel stall check is there for that). In milestone 4, note `/current` while driving normally and while
one wheel is briefly held, then set `OVERCURRENT_A` between the two.

## Battery monitoring (ros2_control)

```
INA237 -> MCU -> /mcu/telemetry -> mockbotq_hardware/BatterySensor   (state interfaces)
                                        -> battery_state_broadcaster -> BatteryState topic
```

`base.launch.py` starts it automatically (`use_battery_control:=false` turns it off). To check it,
with the robot running at milestone 1 (fake readings) or 3+ (real INA237):

```bash
ros2 control list_hardware_interfaces     # battery_state/battery_voltage, _current, _percentage
ros2 topic echo /battery_state_broadcaster/battery_state
```

- `current` is negative while discharging, per the `BatteryState` convention.
- `percentage` is 0.0-1.0, linear between `minimum_voltage` and `maximum_voltage` in
  `mockbotq_config.h` (`BATTERY_MIN_V` 10.0 and `BATTERY_MAX_V` 13.6). From voltage alone it is rough, and
  drops while the motors are pulling current.
- Values are NaN when the INA237 is not answering or telemetry stops for 0.5 s.
- `power_node` still publishes `/current`, `/voltage`, `/battery_state` and runs the overcurrent
  stop. The stop does not depend on ros2_control.

## Start at boot, control over SSH

After `./run.sh` has worked once, on the robot:

```bash
./service/install.sh
systemctl --user start mockbotq
```

From the desktop:

```bash
ROBOT=arduino@<robot-ip> ./service/robotctl.sh status    # or start, stop, restart, logs
```

Stop the service before running `./run.sh` by hand.

## What has and has not been tested

Tested while writing this:

- The sketch compiles for the VENTUNO Q's STM32H5, all four milestones, against headers generated
  from Arduino's Zephyr core and the pinned libraries (compile to object code, using Ubuntu's ARM
  GCC with a small shim; `arduino-cli` itself was not run).
- The sketch's control code was run on a PC against simulated motors with the PID gains in
  `mockbotq_config.h`: speed tracking, reversal, turning, each wheel jammed in turn, stall latch and
  reset, 5.5 A trip, command timeout, INA237 silent, obstacle stop.
- `power_node` and `base_controller` were run on ROS 2 Lyrical (source build) against simulated
  telemetry: `/current`, `/voltage`, `/safety_vel`, `/reset_overcurrent`.
- `mockbotq_hardware` was compiled against ros2_control 6 and run from `base.launch.py` (without the
  proxy) with simulated telemetry: voltage, current, percentage, NaN on invalid or stale data.
- In the same run, twist_mux passed `/key_vel` through and overrode it with zero on overcurrent and on a wheel stall,
  and a changed `WHEEL_DIAMETER` in the header took effect on relaunch.
- Unit tests for kinematics, odometry and packet decoding (`python3 -m pytest test/`).

Not tested:

- Anything on hardware: flashing, pins, interrupts, PWM, I2C devices, ADC scaling, PID gains.
- The live link MCU <-> arduino-router <-> `arduino_proxy`, including the MCU's self-reset.
- `base.launch.py` with the proxy, EKF, joystick, LD19 or OAK-D switched on. Their configs are written but have not been run.
- `run.sh`, the systemd service and `robotctl.sh` (syntax-checked only).
- `imu_node`, `ultrasonic_node` and `distance_test` have not been run against ROS.

## Notes

- `ekf_filter_node` is robot_localization's C++ node, configured here. It is not custom Python.
- If Nav2 is added, have it publish unstamped `Twist` to `/nav_vel`
  (`enable_stamped_cmd_vel: false`).
- For the reSpeaker later: publish to `/voice_vel` and uncomment the voice input in
  `twist_mux.yaml`. Don't publish voice commands straight to `/cmd_vel`.
