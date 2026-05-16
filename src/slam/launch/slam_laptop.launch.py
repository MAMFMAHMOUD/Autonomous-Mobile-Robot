#!/usr/bin/env python3
"""
slam_laptop.launch.py  —  slam
──────────────────────────────
Runs slam_toolbox ONLY on the laptop.
The Pi runs slam_pi_only.launch.py (lidar + rf2o, no slam_toolbox).

Required on both machines:
  export ROS_DOMAIN_ID=42
  Same ROS2 distro (Jazzy)

The laptop subscribes to /scan published by the Pi over WiFi,
and publishes the map→odom TF back to the Pi.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    slam_pkg  = get_package_share_directory('slam')
    slam_cfg  = os.path.join(slam_pkg, 'config', 'slam_params_remote.yaml')

    slam_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            slam_cfg,
            {
                'use_sim_time': False,
                'base_frame':   'base_footprint',
            },
        ],
    )

    return LaunchDescription([slam_node])
