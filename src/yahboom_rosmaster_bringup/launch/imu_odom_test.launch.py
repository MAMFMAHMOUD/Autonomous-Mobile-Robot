#!/usr/bin/env python3
"""
TEMPORARY TEST - IMU-only odometry. Do not merge to main.
"""
import os
import xacro
from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    description_pkg  = FindPackageShare('yahboom_rosmaster_description').find('yahboom_rosmaster_description')
    localization_pkg = FindPackageShare('yahboom_rosmaster_localization').find('yahboom_rosmaster_localization')

    urdf_file  = os.path.join(description_pkg, 'urdf', 'robots', 'rosmaster_x3.urdf.xacro')
    ekf_config = os.path.join(localization_pkg, 'config', 'ekf_imu_test.yaml')

    robot_description = xacro.process_file(urdf_file).toxml()

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': False,
                'publish_frequency': 50.0,
            }]
        ),
        Node(
            package='gy87_imu',
            executable='imu_publisher',
            name='gy87_publisher',
            output='screen',
            remappings=[('imu/raw', 'imu/data_raw')]
        ),
        Node(
            package='imu_filter_madgwick',
            executable='imu_filter_madgwick_node',
            name='madgwick_filter',
            output='screen',
            parameters=[{
                'use_mag': True,
                'publish_tf': False,
                'use_sim_time': False,
                'orientation_stddev': 0.05,
            }]
        ),
        Node(
            package='gy87_imu',
            executable='imu_odom_publisher',
            name='imu_odom_publisher',
            output='screen',
        ),
    ])

