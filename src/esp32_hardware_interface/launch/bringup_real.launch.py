"""
bringup_real.launch.py
──────────────────────
Launches the full stack for the physical robot:

  1. robot_state_publisher  — URDF → TF
  2. ros2_control_node      — hardware interface + controller manager
  3. joint_state_broadcaster — /joint_states
  4. mecanum_drive_controller— /cmd_vel → wheel velocities → /odom
  5. gy87_imu               — IMU publisher (already in your workspace)
  6. ekf_node               — sensor fusion (odom + IMU → /odometry/filtered)

Nav2 is launched separately via rosmaster_x3_navigation.launch.py.

Usage:
  ros2 launch yahboom_rosmaster_bringup bringup_real.launch.py \\
      serial_port:=/dev/ttyUSB0

Arguments:
  serial_port   — ESP32 USB serial device  (default: /dev/ttyUSB0)
  use_sim_time  — always false for real hardware
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    # ── Package share directories ─────────────────────────────────────────────
    desc_share = FindPackageShare("yahboom_rosmaster_description")
    bringup_share = FindPackageShare("yahboom_rosmaster_bringup")
    loc_share = FindPackageShare("yahboom_rosmaster_localization")

    # ── Launch arguments ──────────────────────────────────────────────────────
    serial_port_arg = DeclareLaunchArgument(
        "serial_port",
        default_value="/dev/ttyUSB0",
        description="USB serial port for the ESP32 (e.g. /dev/ttyUSB0)",
    )
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Always false for real hardware.",
    )

    serial_port = LaunchConfiguration("serial_port")
    use_sim_time = LaunchConfiguration("use_sim_time")

    # ── Robot description (URDF/xacro) ────────────────────────────────────────
    # xacro passes the serial_port arg into the esp32_ros2_control macro
    robot_description_content = Command([
        FindExecutable(name="xacro"),
        " ",
        PathJoinSubstitution([desc_share, "urdf", "robot.urdf.xacro"]),
        " serial_port:=", serial_port,
    ])
    robot_description = {"robot_description": robot_description_content}

    # ── Nodes ─────────────────────────────────────────────────────────────────

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[robot_description, {"use_sim_time": use_sim_time}],
    )

    # ros2_control_node hosts the controller manager AND the hardware interface
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        name="controller_manager",
        output="screen",
        parameters=[
            robot_description,
            PathJoinSubstitution([
                desc_share, "config", "rosmaster_x3", "ros2_controllers_real.yaml"
            ]),
            {"use_sim_time": use_sim_time},
        ],
    )

    # Spawners run after the controller manager is up
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    mecanum_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["mecanum_drive_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    # Delay spawners by 3 s to give the controller manager time to start
    # and the ESP32 hardware interface time to open the serial port.
    delayed_spawners = TimerAction(
        period=3.0,
        actions=[joint_state_broadcaster_spawner, mecanum_controller_spawner],
    )

    # IMU node (from your existing gy87_imu package)
    imu_node = Node(
        package="gy87_imu",
        executable="imu_publisher",
        name="imu_publisher",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
    )

    # EKF: fuses /odom (from mecanum_drive_controller) with IMU
    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[
            PathJoinSubstitution([loc_share, "config", "ekf.yaml"]),
            {"use_sim_time": use_sim_time},
        ],
        remappings=[
            ("/odometry/filtered", "/odometry/filtered"),
        ],
    )

    return LaunchDescription([
        # Arguments
        serial_port_arg,
        use_sim_time_arg,

        # Core nodes
        robot_state_publisher,
        ros2_control_node,
        delayed_spawners,

        # Sensors
        imu_node,
        ekf_node,
    ])
