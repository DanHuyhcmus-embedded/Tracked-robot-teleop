# tracked_robot_teleop

ROS1 (Melodic) teleoperation bridge package for a differential-drive tracked robot (Jetson Nano + 2x Arduino Nano over I2C). It subscribes to `/joy` and `/ps2/status` from `ps2_driver`, optionally reads an **MPU6050** 6-axis IMU over I2C, and sends velocity commands over I2C to left (`0x08`) and right (`0x09`) Arduino Nano motor controllers.

## Related Repositories

- **PS2 Driver (`ps2_driver`)**: https://github.com/DanHuyhcmus-embedded/ps2_driver.git
- **Arduino I2C Firmware (`tracked_robot_i2c`)**: https://github.com/DanHuyhcmus-embedded/tracked_robot_i2c.git (`slave_left.ino` at `0x08`, `slave_right.ino` at `0x09`)

## Features

- **Three Control Modes** (switchable via PS2 controller or `/teleop/set_mode`):
  1. **Mode 1 — `MANUAL`**: Direct differential-drive control from PS2 left/right sticks.
  2. **Mode 2 — `STRAIGHT_ASSIST`**: PID heading-hold using MPU6050 yaw when driving forward/backward. Manual steering temporarily suspends heading hold and locks the new heading once the turn ends.
  3. **Mode 3 — `ANGLE_CONTROL`**: Closed-loop relative turns (`±90°`, `±180°`, `±360°`, or custom angles via `/teleop/angle_cmd`) with PID control, proportional slowdown near target, timeout protection, and optional gyro + encoder fusion.
- **Safety & Watchdogs**:
  - Immediate emergency stop (`Cross` button) that also cancels active Mode 3 turns.
  - Automatic stop on PS2 disconnect (`/ps2/status == false`), joystick timeout (`joy_timeout_sec`), or node shutdown.
  - Automatic fallback to `MANUAL` if the MPU6050 is disabled or fails to initialize.
- **IMU & Telemetry Publishing**:
  - Startup stationary gyro bias calibration for MPU6050.
  - Publishes `/imu/data_raw`, `/teleop/yaw_deg`, and latched `/teleop/mode`.

## Repository Structure

```text
tracked_robot_teleop/
├── CMakeLists.txt
├── package.xml
├── setup.py
├── launch/
│   └── teleop.launch                  # Launches ps2_driver + ps2_teleop_i2c
├── scripts/
│   └── ps2_teleop_i2c.py              # Main ROS1 teleop & I2C bridge node
├── src/tracked_robot_teleop/
│   ├── __init__.py
│   ├── controllers.py                 # StraightAssistController & AngleTurnController
│   └── mpu6050.py                     # MPU6050 I2C driver (smbus2)
└── test/
    └── test_controllers.py            # Unit tests for controllers & MPU6050
```

## Hardware & I2C Protocol

All devices share the configured Linux I2C bus (default `/dev/i2c-1`):

| Device | Default I2C Address | Parameter |
| --- | --- | --- |
| Left Arduino Nano | `0x08` (`8`) | `~addr_left` |
| Right Arduino Nano | `0x09` (`9`) | `~addr_right` |
| MPU6050 IMU | `0x68` (`104`) | `~mpu_addr` |

### Arduino I2C Packet Format

- **Stop (`CMD_STOP = 0x00`)**:
  - 1 byte: `[0x00]`
- **Set Velocity (`CMD_SET_VEL = 0x01`)**:
  - 4 bytes: `[0x01, vel_lo, vel_hi, xor_chk]` (`<Bh` little-endian `int16` velocity in ticks/s, followed by 1-byte XOR checksum over the first 3 bytes).
- **Telemetry Read (`9` bytes)**:
  - `<ihh` (`int32` encoder position, `int16` velocity, `int16` PWM) + `uint8` XOR checksum over the first 8 bytes.

## PS2 Controller Mapping

Uses standardized `ps2_driver` button/axis indices:

| Input | Action |
| --- | --- |
| `axes[1]` | Linear velocity (`-1.0` to `1.0`) |
| `axes[2]` | Angular velocity (`-1.0` to `1.0`, inverted if `invert_angular:=true`) |
| **Cross** (`buttons[0]`) | Hold for emergency stop & cancel active Mode 3 turn |
| **Select** (`buttons[8]`) | Toggle Mode 1 (`MANUAL`) ↔ Mode 2 (`STRAIGHT_ASSIST`) |
| **Start** (`buttons[9]`) | Toggle Mode 1 (`MANUAL`) ↔ Mode 3 (`ANGLE_CONTROL`) |

### Mode 3 (`ANGLE_CONTROL`) Turn Shortcuts

Moving the joystick (`|linear| > 0.25` or `|angular| > 0.25`) cancels an active turn.

| Button(s) | Turn Angle |
| --- | --- |
| **D-Pad Left** (`14`) or **Square** (`2`) | `+90°` (Left / CCW) |
| **D-Pad Right** (`15`) or **Circle** (`1`) | `-90°` (Right / CW) |
| **D-Pad Up** (`12`) or **Triangle** (`3`) | `+180°` (hold **R1** (`5`) for `-180°`) |
| **D-Pad Down** (`13`) | `+360°` (hold **R1** (`5`) for `-360°`) |

## ROS Topics

### Subscribed Topics

| Topic | Type | Description |
| --- | --- | --- |
| `/joy` | `sensor_msgs/Joy` | Joystick axes and buttons from `ps2_driver` |
| `/ps2/status` | `std_msgs/Bool` | Controller connection state |
| `/teleop/set_mode` | `std_msgs/Int32` | Switch mode (`1`: Manual, `2`: Straight Assist, `3`: Angle Control) |
| `/teleop/angle_cmd` | `std_msgs/Float32` | Trigger relative turn in degrees (switches to Mode 3 if needed) |

### Published Topics

| Topic | Type | Description |
| --- | --- | --- |
| `/imu/data_raw` | `sensor_msgs/Imu` | Calibrated linear acceleration (m/s²) and angular velocity (rad/s) in `imu_link` |
| `/teleop/yaw_deg` | `std_msgs/Float32` | Integrated yaw angle in `[-180, 180)` degrees |
| `/teleop/mode` | `std_msgs/String` | Latched active mode name (`MANUAL`, `STRAIGHT_ASSIST`, `ANGLE_CONTROL`) |

## Parameters

### Launch Arguments (`launch/teleop.launch`)

| Argument | Default | Description |
| --- | --- | --- |
| `device_path` | `/dev/input/js0` | Joystick device passed to `ps2_driver` |
| `max_vel_ticks_s` | `1500` | Maximum wheel velocity command (ticks/s) |
| `invert_angular` | `false` | Invert steering axis sign |
| `mpu_enabled` | `true` | Enable MPU6050 IMU initialization and modes 2/3 |
| `mpu_addr` | `104` | MPU6050 I2C address (`104` = `0x68`) |
| `invert_gyro_z` | `false` | Invert Z-axis gyro sign |
| `default_mode` | `1` | Initial mode (`1`: Manual, `2`: Straight Assist, `3`: Angle Control) |

### Node Parameters (`ps2_teleop_i2c`)

- **I2C & Teleop**: `i2c_bus` (`1`), `addr_left` (`8`), `addr_right` (`9`), `send_rate_hz` (`30.0`), `joy_timeout_sec` (`0.5`)
- **MPU6050**: `gyro_deadband_dps` (`0.3`), `mpu_calib_samples` (`100`)
- **Mode 2 (`StraightAssistController`)**: `straight_kp` (`0.025`), `straight_ki` (`0.0`), `straight_kd` (`0.004`), `straight_max_corr` (`0.35`)
- **Mode 3 (`AngleTurnController`)**: `angle_kp` (`0.018`), `angle_ki` (`0.001`), `angle_kd` (`0.003`), `angle_max_speed` (`0.65`), `angle_min_speed` (`0.22`), `angle_slowdown_deg` (`25.0`), `angle_tolerance_deg` (`3.0`), `angle_timeout_sec` (`12.0`)
- **Encoder Fusion (Mode 3)**: `use_encoder_fusion` (`true`), `ticks_per_meter` (`0.0`), `track_width_m` (`0.0`), `gyro_fusion_alpha` (`0.85`). Set both `ticks_per_meter > 0` and `track_width_m > 0` to enable complementary fusion with Arduino encoder telemetry.

## Prerequisites & Installation (Jetson Nano / ROS1 Melodic)

1. Install system tools, `smbus2`, and grant joystick/I2C permissions (log out and back in after `usermod`):
   ```bash
   sudo apt-get update
   sudo apt-get install -y i2c-tools joystick python-pip
   pip install smbus2
   sudo usermod -aG input,i2c $USER
   ```

2. Clone `ps2_driver` and `tracked_robot_teleop` into your catkin workspace and build:
   ```bash
   mkdir -p ~/catkin_ws/src
   cd ~/catkin_ws/src
   git clone https://github.com/DanHuyhcmus-embedded/ps2_driver.git
   git clone https://github.com/DanHuyhcmus-embedded/Tracked-robot-teleop.git tracked_robot_teleop
   chmod +x ~/catkin_ws/src/tracked_robot_teleop/scripts/ps2_teleop_i2c.py

   cd ~/catkin_ws
   rosdep install --from-paths src --ignore-src -r -y
   catkin_make
   source devel/setup.bash
   ```

## Usage

Launch `ps2_driver` and `ps2_teleop_i2c` together (keep the robot stationary during startup for MPU6050 gyro calibration):

```bash
roslaunch tracked_robot_teleop teleop.launch
```

Override launch arguments as needed:

```bash
roslaunch tracked_robot_teleop teleop.launch default_mode:=2 max_vel_ticks_s:=1800 invert_gyro_z:=true
```

Switch modes or command a turn from ROS topics:

```bash
# Switch to Mode 2 (Straight Assist)
rostopic pub -1 /teleop/set_mode std_msgs/Int32 "data: 2"

# Command a 90-degree left turn in Mode 3
rostopic pub -1 /teleop/angle_cmd std_msgs/Float32 "data: 90.0"
```

## Testing

Run the unit test suite (does not require ROS or physical I2C hardware):

```bash
PYTHONPATH=src python3 -m unittest discover -s test -v
```

## License

MIT
