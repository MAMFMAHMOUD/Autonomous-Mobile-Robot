# Bug Fixes & Deployment Guide

## Files to copy into your workspace

| Output file | Destination in repo |
|---|---|
| `ros2_controllers.yaml` | `src/yahboom_rosmaster_description/config/rosmaster_x3/ros2_controllers.yaml` |
| `ekf.yaml` | `src/yahboom_rosmaster_localization/config/ekf.yaml` |
| `ekf_odom_only.yaml` | `src/yahboom_rosmaster_localization/config/ekf_odom_only.yaml` ← **new file** |
| `bringup_real.launch.py` | `src/yahboom_rosmaster_bringup/launch/bringup_real.launch.py` |

After copying, rebuild:
```bash
cd ~/ROS2/autonomous-mobile-robot
colcon build --packages-select \
    yahboom_rosmaster_description \
    yahboom_rosmaster_localization \
    yahboom_rosmaster_bringup
source install/setup.bash
```

---

## Bug inventory

### Bug 1 — Joint name mismatch (breaks mecanum controller)
**File:** `ros2_controllers.yaml`

The URDF `mecanum_wheel.urdf.xacro` creates joints named `back_left_wheel_joint` and
`back_right_wheel_joint` (via `side="back_left"` / `side="back_right"`).
The controller yaml referenced `rear_left_wheel_joint` / `rear_right_wheel_joint`.
The controller activates but controls phantom joints that don't exist in the hardware,
so encoders are never read and commands are never sent.

**Fix:** renamed `rear_*` → `back_*` in both the `mecanum_drive_controller` params
and the `joint_state_broadcaster` joints list.

---

### Bug 2 — Double TF publication (odom → base_footprint published twice)
**File:** `ros2_controllers.yaml`

`enable_odom_tf: true` in the mecanum controller AND `publish_tf: true` in `ekf.yaml`
both broadcast the same `odom → base_footprint` transform. ROS TF picks one arbitrarily,
causing the robot pose to jump or freeze.

**Fix:** `enable_odom_tf: false` in `ros2_controllers.yaml`.
The EKF is the single authority for this transform.

---

### Bug 3 — EKF NaN storm on startup (filter diverges immediately)
**File:** `ekf.yaml`

`initial_estimate_covariance` had 36 values (6×6).
`robot_localization`'s state vector is 15-dimensional, so the covariance must be
15×15 = **225 values**. The unpopulated 189 diagonal slots default to zero,
making the matrix singular. The Kalman gain computation inverts this matrix → NaN.

**Fix:** replaced the covariance with a full 225-value identity-scaled matrix.

---

### Bug 4 — Frame inconsistency (base_link vs base_footprint)
**Files:** `ros2_controllers.yaml`, `ekf.yaml`

The controller had `base_frame_id: base_link`.
The EKF had `base_link_frame: base_footprint`.
Nav2 AMCL uses `base_frame_id: "base_footprint"`.

`base_footprint` is the URDF root link (ground-level parent of `base_link`).
All navigation components should agree on this frame.

**Fix:** `base_frame_id: base_footprint` in the controller,
`base_link_frame: base_footprint` in the EKF (already correct, kept).

**Note:** The nav2 params yaml has a minor inconsistency too:
- `bt_navigator.robot_base_frame: base_link`  ← change to `base_footprint`
- `local_costmap.robot_base_frame: base_link` ← change to `base_footprint`
These won't break Nav2 (it will look up the TF chain) but cleaner to fix.

---

### Bug 5 — No odom-only EKF mode (Nav2 broken when with_imu:=false)
**File:** `bringup_real.launch.py`

The original launch skipped the EKF entirely when `with_imu:=false`.
Nav2's controller_server expects `/odometry/filtered` (set in nav2 params as
`odom_topic: "odometry/filtered"`). Without the EKF, Nav2 has no odometry and
cannot plan or follow paths.

**Fix:** EKF always starts. When `with_imu:=false` it loads `ekf_odom_only.yaml`
(encoder odometry only). When `with_imu:=true` it loads `ekf.yaml` (odom + IMU).

---

### Bug 6 — Wrong xacro path in esp32_hardware_interface/launch/bringup_real.launch.py
**File:** `esp32_hardware_interface/launch/bringup_real.launch.py`

Line 178 references `"urdf", "robot.urdf.xacro"` which does not exist.
The actual file is `urdf/robots/rosmaster_x3.urdf.xacro`.

**Fix:** change that path substitution to:
```python
PathJoinSubstitution([desc_share, "urdf", "robots", "rosmaster_x3.urdf.xacro"])
```

---

### Bug 7 — Wheel geometry mismatch (wrong odometry scale)
**File:** `ros2_controllers.yaml`

| Parameter | Controller yaml | URDF xacro |
|---|---|---|
| `wheel_radius` | 0.048 m | 0.0325 m |
| `wheel_separation_x` | 0.100 m | 0.080 m (wheel_xoff) |
| `wheel_separation_y` | 0.095 m | ~0.075 m |

Using the wrong geometry makes the odometry report distances ~48% too large,
which means Nav2 thinks the robot has moved further than it has and will stop short.

**Fix:** updated to match the URDF xacro properties.
**TODO:** measure your physical robot and verify — the URDF values may also be approximate.

---

### Bug 8 — IMU: no i2c group (only relevant on the Raspberry Pi)
Not a laptop issue. When you deploy to the Pi:
```bash
sudo groupadd i2c
sudo usermod -aG i2c $USER
echo 'KERNEL=="i2c-[0-9]*", GROUP="i2c", MODE="0660"' | \
    sudo tee /etc/udev/rules.d/90-i2c.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
# then log out and back in
```

---

### Bug 9 — ESP32 LOG: message appended to ENC: line (harmless but noisy)
**File:** `src/esp32_hardware_interface/src/esp32_hardware_interface.cpp`

On startup the ESP32 sends `ENC:+000000LOG:Encoders reset.` as a single line.
The parser sees this as a malformed ENC packet and warns for every buffered line.

**Fix:** in `serialReaderThread()`, strip any `LOG:` suffix before parsing:
```cpp
// After: if (line.rfind("ENC:", 0) != 0) continue;

auto log_pos = line.find("LOG:");
std::string enc_line = (log_pos != std::string::npos)
                       ? line.substr(0, log_pos)
                       : line;

// Then use enc_line instead of line in the sscanf call:
int parsed = std::sscanf(enc_line.c_str() + 4, "%d,%d,%d,%d",
                         &c[0], &c[1], &c[2], &c[3]);
```

---

## Launch workflows

### A — Laptop only: Gazebo + Nav2 simulation
```bash
# Source first
source ~/ROS2/autonomous-mobile-robot/install/setup.bash

# Launch everything (Gazebo + controllers + EKF + Nav2)
ros2 launch yahboom_rosmaster_bringup rosmaster_x3_navigation.launch.py

# In RViz: use the Nav2 Goal tool to send a goal pose
```

### B — Physical robot, ESP32 only (no IMU yet)
On the Raspberry Pi:
```bash
source ~/ROS2/autonomous-mobile-robot/install/setup.bash

# Terminal 1: bringup (uses ekf_odom_only.yaml automatically)
ros2 launch yahboom_rosmaster_bringup bringup_real.launch.py \
    serial_port:=/dev/ttyUSB0 with_imu:=false

# Terminal 2: Nav2 (on laptop or Pi — set use_sim_time:=false)
ros2 launch yahboom_rosmaster_bringup rosmaster_x3_navigation.launch.py \
    use_gazebo:=false use_sim_time:=false
```

### C — Physical robot, fully fitted (ESP32 + IMU)
```bash
# First: ensure i2c group fix from Bug 8 above is done

ros2 launch yahboom_rosmaster_bringup bringup_real.launch.py \
    serial_port:=/dev/ttyUSB0 with_imu:=true
```

---

## Quick sanity checks after launch

```bash
# Are all 4 wheel joints broadcasting?
ros2 topic echo /joint_states --once

# Is the EKF publishing odometry?
ros2 topic echo /odometry/filtered --once

# Is the TF tree sane? (should show: map→odom→base_footprint→base_link→wheels)
ros2 run tf2_tools view_frames

# Is the mecanum controller active?
ros2 control list_controllers
```
