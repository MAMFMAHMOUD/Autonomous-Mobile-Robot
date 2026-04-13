#!/usr/bin/env python3
"""
Real hardware bringup launch file for Yahboom ROSMASTER X3.
Starts: robot_state_publisher, joint_state_publisher, IMU, EKF.
No Gazebo, no sim time.
"""

import os
import xacro
from launch import LaunchDescription
from launch.actions import TimerAction, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    # ── Paths ──────────────────────────────────────────────────────────────
    description_pkg   = FindPackageShare('yahboom_rosmaster_description').find('yahboom_rosmaster_description')
    localization_pkg  = FindPackageShare('yahboom_rosmaster_localization').find('yahboom_rosmaster_localization')
    imu_pkg           = FindPackageShare('gy87_imu').find('gy87_imu')

    urdf_file   = os.path.join(description_pkg, 'urdf', 'robots', 'rosmaster_x3.urdf.xacro')
    ekf_config  = os.path.join(localization_pkg, 'config', 'ekf.yaml')
    imu_launch  = os.path.join(imu_pkg, 'launch', 'imu.launch.py')

    # Process xacro once at launch time
    robot_description = xacro.process_file(urdf_file).toxml()

    # ── Nodes ──────────────────────────────────────────────────────────────

    # 1. Robot state publisher — publishes /robot_description topic + TF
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


    # 3. IMU publisher + Madgwick filter
    imu_node = Node(
        package='gy87_imu',
        executable='imu_publisher',
        name='gy87_publisher',
        output='screen',
        remappings=[
            ('imu/raw', 'imu/data_raw'),
        ]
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

    # 4. EKF localization — delayed to let IMU warm up
    ekf_node = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='robot_localization',
                executable='ekf_node',
                name='ekf_filter_node',
                output='screen',
                parameters=[
                    ekf_config,
                    {'use_sim_time': False}
                ]
            )
        ]
    )

    return LaunchDescription([
        robot_state_publisher,
        imu_node,
        imu_filter_node,
        ekf_node,
    ])
