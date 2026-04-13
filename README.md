# Autonomous Mobile Robot

A ROS 2 autonomous mobile robot built on a Raspberry Pi 5, featuring a mecanum wheel drive system, SLAM-based navigation, and a suite of onboard sensors.

## Hardware

| Component | Details |
|---|---|
| Compute | Raspberry Pi 5 |
| Motor Controller | ESP32 — PID control + encoder feedback via serial |
| Drive System | 4× Mecanum wheels with DC motors and encoders |
| LiDAR | Slamtec RPLIDAR A1M8 — 360°, 12 m range |
| IMU | GY-87 (MPU6050 + HMC5883L + BMP180) |
| OLED Display | SSD1306 0.96" 128×64 I²C |
| LCD Display | 16×2 I²C |

## Architecture

```
ESP32  ──serial──►  Raspberry Pi 5  ◄──USB──  RPLIDAR A1M8
                         │
                    ROS 2 Humble
                         │
         ┌───────────────┼───────────────┐
         ▼               ▼               ▼
  mecanum_drive     gy87_imu       oled_animations
  odometry          localization   SLAM / navigation
```

## Packages

| Package | Description |
|---|---|
| `mecanum_drive_controller` | Mecanum kinematics, odometry from encoder ticks via ESP32 serial |
| `gy87_imu` | GY-87 IMU driver (I²C) |
| `oled_animations` | Lottie animation player for the SSD1306 OLED display |
| `yahboom_rosmaster_bringup` | Launch files for full robot bringup |
| `yahboom_rosmaster_description` | URDF / robot model |
| `yahboom_rosmaster_gazebo` | Gazebo simulation |
| `yahboom_rosmaster_localization` | Localization stack |
| `yahboom_rosmaster_navigation` | Nav2 configuration |
| `yahboom_rosmaster_msgs` | Custom message definitions |
| `yahboom_rosmaster_system_tests` | System-level tests |

## Prerequisites

### System dependencies
```bash
sudo apt update
sudo apt install python3.12-venv python3-pip python3-dev gcc
```

### Enable I²C (for OLED and IMU)
```bash
sudo raspi-config
# Interface Options → I2C → Enable
```

### Enable serial (for ESP32)
```bash
sudo raspi-config
# Interface Options → Serial Port → Disable login shell → Enable serial hardware
```

Then add your user to the `dialout` group:
```bash
sudo usermod -aG dialout $USER
```

## Build

```bash
cd ~/ros-projects/Autonomous-Mobile-Robot
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```

## Usage

### Full robot bringup
```bash
ros2 launch yahboom_rosmaster_bringup bringup.launch.py
```

### OLED animations only
```bash
ros2 launch oled_animations oled.launch.py
```

Play an animation:
```bash
ros2 topic pub --once /oled/play std_msgs/String "data: 'search'"
ros2 topic pub --once /oled/play std_msgs/String "data: 'seq:search:2,spinner-1:1.5,check:1'"
ros2 topic pub --once /oled/stop std_msgs/Empty "{}"
```

Or via CLI:
```bash
oled_play search
oled_play --list
oled_play --seq "search:2, spinner-1:1.5, check:1"
```

### Simulation (Gazebo)
```bash
ros2 launch yahboom_rosmaster_gazebo gazebo.launch.py
```

## License

MIT