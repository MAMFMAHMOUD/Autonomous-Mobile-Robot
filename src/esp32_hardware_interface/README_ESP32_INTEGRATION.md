# ESP32 ↔ Nav2 Integration Guide

## Overview

This document explains the full integration between the ESP32 motor/encoder
board and the ROS2/Nav2 stack running on the Raspberry Pi.

```
┌─────────────────────────────────────────────────────────────┐
│                     Raspberry Pi                            │
│                                                             │
│  Nav2  ──► /cmd_vel                                         │
│              │                                              │
│  mecanum_drive_controller  (ros2_control plugin)            │
│    ├── reads  joint states  (position, velocity)            │
│    ├── writes joint commands (velocity rad/s)               │
│    └── publishes /odom                                      │
│              │                                              │
│  ESP32HardwareInterface  (ros2_control SystemInterface)     │
│    └── owns /dev/ttyUSB0  ─── USB serial ────┐             │
│                                               │             │
└───────────────────────────────────────────────┼─────────────┘
                                                │
┌───────────────────────────────────────────────┼─────────────┐
│                     ESP32                     │             │
│                                               │             │
│  esp32_ros_bridge.ino                         │             │
│    ├── Robot::update()  (loop())              │             │
│    ├── sends  ENC:c0,c1,c2,c3\n  @ 100 Hz    │             │
│    └── receives VEL:v0,v1,v2,v3\n            │             │
│              │                                              │
│    MotorChannel  ──► L298N ──► DC motor                     │
│    EncoderChannel ◄── quadrature encoder                    │
└─────────────────────────────────────────────────────────────┘
```

---

## Files Created

```
src/
├── esp32_hardware_interface/          ← NEW C++ ros2_control plugin
│   ├── include/esp32_hardware_interface/
│   │   └── esp32_hardware_interface.hpp
│   ├── src/
│   │   └── esp32_hardware_interface.cpp
│   ├── esp32_hardware_interface_plugin.xml
│   ├── CMakeLists.txt
│   └── package.xml
│
├── esp32_firmware/                    ← NEW Arduino firmware
│   └── esp32_ros_bridge.ino
│
└── yahboom_rosmaster_description/
    ├── config/rosmaster_x3/
    │   └── ros2_controllers_real.yaml ← NEW real-hardware controller config
    └── urdf/
        └── esp32_ros2_control.urdf.xacro  ← NEW hardware interface declaration
```

---

## Serial Protocol

All messages are newline-terminated ASCII.  No binary, no checksums — easy
to debug with a serial monitor.

| Direction    | Format                                    | Rate    |
|--------------|-------------------------------------------|---------|
| ESP32 → Pi   | `ENC:+0001234,+0002345,-0003456,+0004567` | 100 Hz  |
| Pi   → ESP32 | `VEL:+01.234,-00.567,+00.891,-01.234`     | 50 Hz   |
| Pi   → ESP32 | `RESET`                                   | on boot |
| ESP32 → Pi   | `LOG:some text`                           | ad-hoc  |

- **ENC**: 4 cumulative signed encoder counts since last RESET.
  Cumulative counts avoid dropped-message position drift.
- **VEL**: 4 wheel shaft velocities in **rad/s**.  The ESP32 converts to PWM.
- **RESET**: Pi sends this on activation to zero all counts.
- **LOG**: ESP32 debug messages — the hardware interface ignores these.

### Why cumulative counts, not deltas?

If a serial message is dropped, a delta-based scheme accumulates error
permanently.  With cumulative counts, the Pi always knows the true absolute
position; a single dropped message causes one missed velocity sample only.

---

## Motor ↔ Joint Mapping

The joint order in the hardware interface **must** match the motor index
in the ESP32 firmware.  Verify this with the motor forward/reverse test:

| ESP32 Index | Joint Name               | Motor Pins |
|-------------|--------------------------|------------|
| 0           | front_left_wheel_joint   | 16, 17     |
| 1           | front_right_wheel_joint  | 18, 19     |
| 2           | rear_left_wheel_joint    | 21, 22     |
| 3           | rear_right_wheel_joint   | 23, 25     |

**How to verify the mapping:**
1. Flash `esp32_ros_bridge.ino` and run bringup.
2. Open a terminal:
   ```bash
   ros2 topic pub /mecanum_drive_controller/cmd_vel geometry_msgs/msg/Twist \
     "{linear: {x: 0.1}}" --once
   ```
3. All 4 wheels should spin forward at the same speed.
4. If a wheel spins backward, negate its `counts_per_rev` entry (or physically
   swap its motor wires) and re-verify.

---

## Encoder Parameters

```
counts_per_rev = PPR × gear_ratio × quadrature_multiplier
              = 11  × 34         × 2   (half-quad)
              = 748
```

The firmware uses `attachHalfQuad` (2× multiplier).  Switching to
`attachFullQuad` doubles resolution to 1496 counts/rev — update both the
firmware constant and the URDF parameter if you do this.

---

## Step-by-Step Setup

### 1. Flash the ESP32

Copy `src/esp32_firmware/esp32_ros_bridge.ino` to your Arduino project folder
(the folder name must match the `.ino` filename: `esp32_ros_bridge/`).

Install library (Arduino Library Manager):
- **ESP32Encoder** by Kevin Harrington

Flash to the ESP32, then verify with Serial Monitor at 115200 baud:
```
LOG:ESP32 ready. Waiting for commands.
ENC:+00000000,+00000000,+00000000,+00000000
ENC:+00000000,+00000000,+00000000,+00000000
...
```
Spin a motor manually — the counts should change.

### 2. Identify the serial port on the Pi

```bash
ls /dev/ttyUSB* /dev/ttyACM*   # before connecting ESP32
# plug in the USB cable
ls /dev/ttyUSB* /dev/ttyACM*   # new entry is your ESP32
```

Give your user permission (once):
```bash
sudo usermod -aG dialout $USER
# log out and back in
```

### 3. Add the xacro include to your URDF

In your main `robot.urdf.xacro`, add:

```xml
<xacro:include filename="$(find yahboom_rosmaster_description)/urdf/esp32_ros2_control.urdf.xacro"/>

<xacro:esp32_ros2_control
    serial_port="$(arg serial_port)"
    baud_rate="115200"
    counts_per_rev="748.0"
    max_wheel_rad_s="14.66"/>
```

Also declare the `serial_port` xacro arg:
```xml
<xacro:arg name="serial_port" default="/dev/ttyUSB0"/>
```

### 4. Update your robot geometry in ros2_controllers_real.yaml

Measure and fill in:
- `wheel_separation_x` — half the front-to-rear wheelbase (meters)
- `wheel_separation_y` — half the left-to-right track width (meters)
- `wheel_radius`       — mecanum wheel radius (meters)

### 5. Build

```bash
cd ~/ROS2/autonomous-mobile-robot
colcon build --packages-select esp32_hardware_interface yahboom_rosmaster_description yahboom_rosmaster_bringup
source install/setup.bash
```

### 6. Launch

```bash
ros2 launch yahboom_rosmaster_bringup bringup_real.launch.py \
    serial_port:=/dev/ttyUSB0
```

Check that the hardware interface activates:
```
[controller_manager]: Configured and activated mecanum_drive_controller
```

### 7. Verify topics

```bash
ros2 topic hz /odom                    # should be ~50 Hz
ros2 topic echo /joint_states          # 4 wheel positions + velocities
ros2 topic hz /mecanum_drive_controller/cmd_vel   # 0 Hz until you send commands
```

### 8. Test motion

```bash
# Slow forward
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.1, y: 0.0, z: 0.0}, angular: {z: 0.0}}" --rate 10

# Strafe left (mecanum only)
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.1, z: 0.0}, angular: {z: 0.0}}" --rate 10

# Spin in place
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {z: 0.3}}" --rate 10
```

---

## Tuning Guide

### Dead-band

In the firmware, `MotorChannel::setVelocity()` ignores commands with PWM < 5.
If your motors don't respond to small commands, increase this threshold.
If you get a jitter at rest, increase it.

### max_wheel_rad_s

`14.66 rad/s` = 140 RPM output shaft speed.  If your motors run faster,
increase this value in both the URDF parameter and the firmware constant
`MAX_WHEEL_RAD_S`.  If the motors don't reach commanded speed, Nav2's
velocity limits will self-limit before this cap is hit.

### counts_per_rev

If odometry drifts rotationally (the robot turns when it should go straight):
- Physically measure 1 full wheel revolution → count the ticks → update this.
- Use: `ros2 topic echo /joint_states` and rotate the wheel by hand exactly
  one revolution.

### Controller update rate

`update_rate: 50` in `ros2_controllers_real.yaml` means read+write every 20 ms.
The ESP32 sends at 100 Hz so the hardware interface always has fresh data.
Increase to 100 if you want tighter control; the serial bandwidth supports it.

---

## Troubleshooting

| Symptom | Likely cause | Fix |
|---------|--------------|-----|
| "Cannot open /dev/ttyUSB0" | Permissions or wrong port | `sudo usermod -aG dialout $USER` and re-login; check `dmesg \| tail` |
| Encoder counts don't change | Wrong encoder pins, or missing pull-up | Check `ENC_PINS` array; `useInternalWeakPullResistors = puType::up` must be set |
| Motor runs backward in ROS but forward in test | Joint→motor index mismatch | Swap IN1/IN2 wires for that motor, or negate its encoder offset in firmware |
| Odometry drifts fast | Wrong `counts_per_rev` or `wheel_radius` | Measure and update both in URDF xacro |
| "Malformed VEL command" in serial monitor | Pi sending before ESP32 booted | The 3-second spawner delay handles this; if it persists, increase the `TimerAction` period |
| mecanum_drive_controller not activating | URDF joint names ≠ yaml joint names | Make sure `front_left_wheel_joint` etc. match exactly in URDF and yaml |

---

## Architecture Decisions

### Why not micro-ROS?

micro-ROS is powerful but adds significant complexity:
- Needs a separate micro-ROS agent process
- Requires matching micro-ROS library version to the Pi's ROS2 distro
- DDS overhead for simple 4-float messages is unnecessary
- Serial protocol is trivial to debug with any serial monitor

The direct-serial hardware interface approach is:
- Zero extra processes
- Debuggable with Arduino Serial Monitor
- ~10 lines of protocol
- Full control over timing

### Why ros2_control instead of a standalone ROS2 node?

ros2_control gives you:
- **Synchronised read+write** in a single control loop tick — no topic latency
  between "read encoder" and "send command"
- **mecanum_drive_controller** for free — kinematics, velocity limiting,
  acceleration ramps, and odometry are already implemented and Nav2-compatible
- **Lifecycle management** — hardware is stopped cleanly on shutdown
- **Standard interfaces** — RViz, joint_state_broadcaster, diagnostics all work

### Why cumulative encoder counts?

Lost serial messages cause permanent drift with delta encoding.
Cumulative counts mean a dropped message = one missed velocity sample.
The Pi always knows true absolute position.
