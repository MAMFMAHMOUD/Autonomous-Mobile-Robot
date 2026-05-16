#!/usr/bin/env python3
"""
slam_unified.launch.py  —  slam
──────────────────────────────────────────────────────────────────────────────
One-command launch for the full perception stack:
  1. sllidar_node           — A1 LiDAR driver → /scan
  2. rf2o_laser_odometry    — scan-matching odom → /odom_rf2o  (EKF source 2)
  3. slam_toolbox           — online async SLAM → /map

Launch arguments
────────────────
  lidar_port   USB serial device for the RPLiDAR (default: /dev/ttyUSB1)

Usage
─────
  ros2 launch slam slam_unified.launch.py
  ros2 launch slam slam_unified.launch.py lidar_port:=/dev/ttyUSB2
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.actions import ExecuteProcess, TimerAction


def generate_launch_description():

    slam_pkg_path = get_package_share_directory('slam')
    slam_config   = os.path.join(slam_pkg_path, 'config', 'slam_params.yaml')

    # ── Launch arguments ──────────────────────────────────────────────────────
    lidar_port_arg = DeclareLaunchArgument(
        'lidar_port',
        default_value='/dev/ttyUSB1',
        description='USB serial port for the RPLiDAR A1 (e.g. /dev/ttyUSB1)',
    )
    lidar_port = LaunchConfiguration('lidar_port')

    # ── 1. RPLiDAR A1 driver ──────────────────────────────────────────────────
    # Publishes /scan at ~10 Hz.
    lidar_node = Node(
        package='sllidar_ros2',
        executable='sllidar_node',
        name='sllidar_node',
        output='screen',
        parameters=[{
            'channel_type':     'serial',
            'serial_port':      lidar_port,
            'serial_baudrate':  115200,
            'frame_id':         'laser_frame',
            'inverted':         False,
            'angle_compensate': True,
            'scan_mode':        'Sensitivity',
        }],
    )

    # ── 2. rf2o laser odometry ────────────────────────────────────────────────
    # publish_tf MUST be False — EKF owns the odom→base_footprint TF.
    # Delayed 1 s to ensure /scan is flowing before rf2o initialises.
    rf2o_node = TimerAction(
        period=1.0,
        actions=[
            Node(
                package='rf2o_laser_odometry',
                executable='rf2o_laser_odometry_node',
                name='rf2o_laser_odometry',
                output='screen',
                parameters=[{
                    'laser_scan_topic':    '/scan',
                    'odom_topic':          '/odom_rf2o',
                    'publish_tf':          False,
                    'base_frame_id':       'base_footprint',
                    'odom_frame_id':       'odom',
                    'init_pose_from_topic': '',
                    'freq':                10.0,
                }],
            )
        ],
    )

    # ── 3. slam_toolbox (online async mapping) ────────────────────────────────
    # Delayed 2 s to let the TF tree stabilise before SLAM starts.
    slam_toolbox = TimerAction(
        period=2.0,
        actions=[
            Node(
                package='slam_toolbox',
                executable='async_slam_toolbox_node',
                name='slam_toolbox',
                output='screen',
                parameters=[
                    slam_config,
                    {
                        'use_sim_time': False,
                        'base_frame':   'base_footprint',
                    },
                ],
            )
        ],
    )

    # Configure slam_toolbox after it has had time to start
    configure_slam = TimerAction(
        period=6.0,   # wait 6s: sllidar(0s) + rf2o(1s delay) + slam_toolbox(2s delay) + margin
        actions=[ExecuteProcess(
            cmd=['ros2', 'lifecycle', 'set', '/slam_toolbox', 'configure'],
            output='screen'
        )]
    )

    # Activate slam_toolbox 3 seconds after configure
    activate_slam = TimerAction(
        period=9.0,
        actions=[ExecuteProcess(
            cmd=['ros2', 'lifecycle', 'set', '/slam_toolbox', 'activate'],
            output='screen'
        )]
    )

    return LaunchDescription([
        lidar_port_arg,
        lidar_node,
        rf2o_node,
        slam_toolbox,
        configure_slam,
        activate_slam,
    ])
