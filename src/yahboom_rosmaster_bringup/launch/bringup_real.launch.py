#!/usr/bin/env python3
"""
bringup_real.launch.py  —  yahboom_rosmaster_bringup
─────────────────────────────────────────────────────
Launches the full stack for the physical robot.

Nodes started:
  1. robot_state_publisher   — URDF → TF static transforms
  2. ros2_control_node       — ESP32 hardware interface + controller manager
  3. joint_state_broadcaster — publishes /joint_states
  4. mecanum_drive_controller— /cmd_vel → wheel velocities → /odom
  5. ekf_node                — only when use_ekf:=true
                               uses odom-only config unless with_imu:=true
  6. imu_publisher           — GY-87 raw data          (only when with_imu:=true)
  7. madgwick_filter         — IMU orientation fusion   (only when with_imu:=true)

Nav2 is launched separately via rosmaster_x3_navigation.launch.py.

TF ownership
────────────
  EKF disabled (encoders-only mode, default):
    mecanum_drive_controller publishes odom → base_footprint TF directly.
    Nav2 / RViz subscribe to /mecanum_drive_controller/odom.

  EKF enabled (use_ekf:=true or with_imu:=true):
    enable_odom_tf is overridden to false on the controller so the EKF
    exclusively owns the odom → base_footprint TF.
    Nav2 / RViz subscribe to /odometry/filtered.

Usage examples
──────────────
  # Encoders only — no EKF, simplest mode (default):
  ros2 launch yahboom_rosmaster_bringup bringup_real.launch.py

  # Encoders + EKF:
  ros2 launch yahboom_rosmaster_bringup bringup_real.launch.py use_ekf:=true

  # Fully fitted — ESP32 + GY-87 IMU (implies use_ekf:=true):
  ros2 launch yahboom_rosmaster_bringup bringup_real.launch.py with_imu:=true

Launch arguments
────────────────
  serial_port  — ESP32 USB serial device        (default: auto-detected)
  use_ekf      — run robot_localization EKF node (default: false)
                 automatically forced true when with_imu:=true
  with_imu     — enable GY-87 IMU + Madgwick + IMU-fused EKF (default: false)
  use_sim_time — always false for real hardware
"""

import os
import glob
import time


def find_esp32_port() -> str:
    """
    Probe every /dev/ttyUSB* at 115200 baud and return the first one
    that sends an ENC: line (the ESP32 motor controller).
    Falls back to /dev/ttyUSB0 if nothing responds.
    """
    for port in sorted(glob.glob('/dev/ttyUSB*')):
        try:
            import serial as _s
            with _s.Serial(port, 115200, timeout=0.5) as s:
                time.sleep(0.2)
                data = s.read(256).decode('ascii', errors='ignore')
                if 'ENC:' in data:
                    print(f'[bringup] ESP32 auto-detected on {port}')
                    return port
        except Exception:
            continue
    print('[bringup] ESP32 not found by probe, defaulting to /dev/ttyUSB0')
    return '/dev/ttyUSB0'


from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    # ── Package paths ─────────────────────────────────────────────────────────
    desc_pkg = FindPackageShare("yahboom_rosmaster_description").find(
        "yahboom_rosmaster_description"
    )
    loc_pkg = FindPackageShare("yahboom_rosmaster_localization").find(
        "yahboom_rosmaster_localization"
    )

    urdf_file        = os.path.join(desc_pkg, 'urdf', 'robots', 'rosmaster_x3.urdf.xacro')
    controllers_yaml = os.path.join(desc_pkg, 'config', 'rosmaster_x3', 'ros2_controllers.yaml')
    ekf_with_imu = os.path.join(loc_pkg, "config", "ekf.yaml")
    ekf_odom_only = os.path.join(loc_pkg, "config", "ekf_odom_only.yaml")

    # ── xacro → URDF string ───────────────────────────────────────────────────
    import xacro
    robot_description_str = xacro.process_file(
        urdf_file, mappings={'use_gazebo': 'false'}
    ).toxml()

    # ── Launch arguments ──────────────────────────────────────────────────────
    serial_port_arg = DeclareLaunchArgument(
        'serial_port',
        default_value=find_esp32_port(),
        description='USB serial port for the ESP32 (e.g. /dev/ttyUSB0)',
    )

    use_ekf_arg = DeclareLaunchArgument(
        "use_ekf",
        default_value="false",
        description=(
            "Run the robot_localization EKF node. "
            "false = encoders-only mode: controller owns the odom TF directly. "
            "true  = EKF runs; controller TF is disabled automatically. "
            "Automatically forced true when with_imu:=true."
        ),
    )

    with_imu_arg = DeclareLaunchArgument(
        "with_imu",
        default_value="false",
        description=(
            "Launch GY-87 IMU publisher + Madgwick filter + IMU-fused EKF. "
            "Implies use_ekf:=true."
        ),
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Always false for real hardware.',
    )

    serial_port  = LaunchConfiguration('serial_port')
    use_ekf = LaunchConfiguration("use_ekf")
    with_imu     = LaunchConfiguration('with_imu')
    use_sim_time = LaunchConfiguration('use_sim_time')

    # True when either use_ekf:=true OR with_imu:=true
    ekf_enabled = PythonExpression(
        [
            "'true' if ('true' in '",
            use_ekf,
            "' or 'true' in '",
            with_imu,
            "') else 'false'",
        ]
    )

    # ── 1. Robot state publisher ───────────────────────────────────────────────
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_str,
            'use_sim_time': False,
            'publish_frequency': 50.0,
        }],
    )

    # ── 2. ros2_control node — two variants, mutually exclusive ───────────────
    #
    #   The override dict uses proper ros__parameters nesting so it
    #   serialises correctly to a temp YAML file at launch time.
    #   It is appended after controllers_yaml so it always wins.
    #
    #   EKF disabled → enable_odom_tf: true   controller owns odom→base_footprint TF
    #   EKF enabled  → enable_odom_tf: false  EKF owns the TF; avoids TF conflicts

    _control_base_params = [
        {"robot_description": robot_description_str},
        controllers_yaml,
        {"use_sim_time": False},
    ]

    ros2_control_node_no_ekf = Node(
        package="controller_manager",
        executable="ros2_control_node",
        name="controller_manager",
        output="screen",
        parameters=_control_base_params
        + [
            {"mecanum_drive_controller": {"ros__parameters": {"enable_odom_tf": True}}},
        ],
        remappings=[("/mecanum_drive_controller/tf_odometry", "/tf")],  # ADD THIS
        condition=UnlessCondition(ekf_enabled),
    )

    ros2_control_node_with_ekf = Node(
        package="controller_manager",
        executable="ros2_control_node",
        name="controller_manager",
        output="screen",
        parameters=_control_base_params
        + [
            {
                "mecanum_drive_controller": {
                    "ros__parameters": {"enable_odom_tf": False}
                }
            },
        ],
        remappings=[("/mecanum_drive_controller/tf_odometry", "/tf")],  # ADD THIS
        condition=IfCondition(ekf_enabled),
    )

    # ── 3. Controller spawners (delayed 3 s) ───────────────────────────────────
    spawn_jsb = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    spawn_mdc = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "mecanum_drive_controller",
            "--controller-manager",
            "/controller_manager",
        ],
        output="screen",
    )

    delayed_spawners = TimerAction(period=3.0, actions=[spawn_jsb, spawn_mdc])

    # ── 4. EKF — only when ekf_enabled ────────────────────────────────────────
    #
    #   with_imu=true  → ekf.yaml          (odom0 + imu0)
    #   with_imu=false → ekf_odom_only.yaml (odom0 only)

    ekf_imu_node = TimerAction(
        period=4.0,
        actions=[
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_filter_node",
                output="screen",
                parameters=[ekf_with_imu, {"use_sim_time": False}],
                condition=IfCondition(with_imu),
            )
        ],
    )

    ekf_odom_only_node = TimerAction(
        period=4.0,
        actions=[
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_filter_node",
                output="screen",
                parameters=[ekf_odom_only, {"use_sim_time": False}],
                # runs when EKF is on but IMU is not connected
                condition=IfCondition(
                    PythonExpression(
                        [
                            "'true' if ('true' in '",
                            ekf_enabled,
                            "' and 'true' not in '",
                            with_imu,
                            "') else 'false'",
                        ]
                    )
                ),
            )
        ],
    )

    # ── 5. IMU stack — only when with_imu:=true ────────────────────────────────
    imu_node = Node(
        package='gy87_imu',
        executable='imu_publisher',
        name='gy87_publisher',
        output='screen',
        remappings=[('imu/raw', 'imu/data_raw')],
        condition=IfCondition(with_imu),
    )

    imu_filter_node = Node(
        package="imu_filter_madgwick",
        executable="imu_filter_madgwick_node",
        name="madgwick_filter",
        output="screen",
        parameters=[
            {
                "use_mag": True,
                "publish_tf": False,
                "use_sim_time": False,
            }
        ],
        condition=IfCondition(with_imu),
    )

    # ── 6. cmd_vel relay ──────────────────────────────────────────────────────
    cmd_vel_relay_node = Node(
        package='yahboom_rosmaster_bringup',
        executable='cmd_vel_relay.py',
        name='cmd_vel_relay',
        output='screen',
    )

    # ── Launch description ─────────────────────────────────────────────────────
    return LaunchDescription(
        [
            serial_port_arg,
            use_ekf_arg,
            with_imu_arg,
            use_sim_time_arg,
            robot_state_publisher,
            # Exactly one of these two starts depending on ekf_enabled
            ros2_control_node_no_ekf,
            ros2_control_node_with_ekf,
            delayed_spawners,
            ekf_imu_node,
            ekf_odom_only_node,
            imu_node,
            imu_filter_node,
            cmd_vel_relay_node,
        ]
    )
