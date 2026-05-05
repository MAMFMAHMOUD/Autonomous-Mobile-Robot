#!/usr/bin/env python3
import os
import xacro
from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    # ── Paths ─────────────────────────────────────────────────────────────
    description_pkg  = FindPackageShare('yahboom_rosmaster_description').find('yahboom_rosmaster_description')
    localization_pkg = FindPackageShare('yahboom_rosmaster_localization').find('yahboom_rosmaster_localization')
    imu_pkg          = FindPackageShare('gy87_imu').find('gy87_imu')

    urdf_file        = os.path.join(description_pkg, 'urdf', 'robots', 'rosmaster_x3.urdf.xacro')
    controllers_yaml = os.path.join(description_pkg, 'config', 'rosmaster_x3', 'ros2_controllers.yaml')
    ekf_config       = os.path.join(localization_pkg, 'config', 'ekf.yaml')

    # Process xacro with use_gazebo:=false so the real hardware plugin is selected
    robot_description = xacro.process_file(
        urdf_file, mappings={'use_gazebo': 'false'}
    ).toxml()

    # ── 1. Robot state publisher ──────────────────────────────────────────
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': False,
            'publish_frequency': 50.0,
        }]
    )

    # ── 2. micro-ROS agent — bridges Arduino ↔ ROS2 ──────────────────────
    # Change /dev/ttyACM0 to whatever port your Arduino is on
    micro_ros_agent = Node(
        package='micro_ros_agent',
        executable='micro_ros_agent',
        name='micro_ros_agent',
        output='screen',
        arguments=['serial', '--dev', '/dev/ttyACM0', '-b', '115200']
    )

    # ── 3. ros2_control node — loads the hardware interface + controllers ─
    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        name='controller_manager',
        output='screen',
        parameters=[
            {'robot_description': robot_description},
            controllers_yaml,
        ]
    )

    # ── 4. Spawn controllers (delayed so controller_manager is ready) ─────
    spawn_joint_state_broadcaster = TimerAction(
        period=2.0,
        actions=[Node(
            package='controller_manager',
            executable='spawner',
            arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        )]
    )

    spawn_mecanum_controller = TimerAction(
        period=3.0,
        actions=[Node(
            package='controller_manager',
            executable='spawner',
            arguments=['mecanum_drive_controller', '--controller-manager', '/controller_manager'],
        )]
    )

    # ── 5. IMU ────────────────────────────────────────────────────────────
    imu_node = Node(
        package='gy87_imu',
        executable='imu_publisher',
        name='gy87_publisher',
        output='screen',
        remappings=[('imu/raw', 'imu/data_raw')]
    )

    imu_filter_node = Node(
        package='imu_filter_madgwick',
        executable='imu_filter_madgwick_node',
        name='madgwick_filter',
        output='screen',
        parameters=[{
            'use_mag': True,
            'publish_tf': False,
            'use_sim_time': False,
        }]
    )

    # ── 6. EKF — delayed to let IMU and odometry warm up ─────────────────
    ekf_node = TimerAction(
        period=5.0,
        actions=[Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_config, {'use_sim_time': False}]
        )]
    )

    return LaunchDescription([
        robot_state_publisher,
        micro_ros_agent,
        ros2_control_node,
        spawn_joint_state_broadcaster,
        spawn_mecanum_controller,
        imu_node,
        imu_filter_node,
        ekf_node,
    ])
