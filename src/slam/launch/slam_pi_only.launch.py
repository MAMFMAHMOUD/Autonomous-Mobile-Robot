#!/usr/bin/env python3
"""
slam_pi_only.launch.py  —  slam
────────────────────────────────
Runs lidar driver + rf2o only. Use when slam_toolbox is offloaded to laptop.
Pair with slam_laptop.launch.py on the laptop.
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    lidar_port_arg = DeclareLaunchArgument(
        'lidar_port',
        default_value='/dev/ttyUSB1',
        description='USB serial port for the RPLiDAR A1',
    )

    lidar_node = Node(
        package='sllidar_ros2',
        executable='sllidar_node',
        name='sllidar_node',
        output='screen',
        parameters=[{
            'channel_type':     'serial',
            'serial_port':      LaunchConfiguration('lidar_port'),
            'serial_baudrate':  115200,
            'frame_id':         'laser_frame',
            'inverted':         False,
            'angle_compensate': True,
            'scan_mode':        'Sensitivity',
        }],
    )

    rf2o_node = TimerAction(
        period=1.0,
        actions=[Node(
            package='rf2o_laser_odometry',
            executable='rf2o_laser_odometry_node',
            name='rf2o_laser_odometry',
            output='screen',
            parameters=[{
                'laser_scan_topic':     '/scan',
                'odom_topic':           '/odom_rf2o',
                'publish_tf':           False,
                'base_frame_id':        'base_footprint',
                'odom_frame_id':        'odom',
                'init_pose_from_topic': '',
                'freq':                 10.0,
            }],
        )]
    )

    return LaunchDescription([lidar_port_arg, lidar_node, rf2o_node])
