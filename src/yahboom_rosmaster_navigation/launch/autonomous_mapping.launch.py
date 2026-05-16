import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    nav_pkg   = get_package_share_directory('yahboom_rosmaster_navigation')
    slam_pkg  = get_package_share_directory('slam')
    bringup_pkg = get_package_share_directory('yahboom_rosmaster_bringup')

    explore_params = {
        'robot_base_frame':        'base_footprint',
        'costmap_topic':           '/global_costmap/costmap',
        'costmap_updates_topic':   '/global_costmap/costmap_updates',
        'visualize':               True,
        'planner_frequency':       0.5,
        'progress_timeout':        30.0,
        'potential_scale':         3.0,
        'gain_scale':              1.0,
        'transform_tolerance':     0.5,
        'min_frontier_size':       0.3,
    }

    return LaunchDescription([

        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use simulation clock if true'),

        # ── 1. Hardware bringup (motors, IMU, joint states) ──────────────────
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup_pkg, 'launch', 'bringup_real.launch.py')),
            launch_arguments={'with_imu': 'true'}.items()),

        # ── 2. SLAM + LiDAR + rf2o + slam_toolbox ────────────────────────────
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(slam_pkg, 'launch', 'slam_unified.launch.py'))),

        # ── 3. Nav2 stack — delayed 15s to let slam_toolbox publish /map ────────
        TimerAction(
            period=15.0,
            actions=[IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav_pkg, 'launch', 'rosmaster_x3_navigation.launch.py')))]),

        # ── 4. explore_lite — delayed 25s to let Nav2 fully activate ─────────
        TimerAction(
            period=25.0,
            actions=[Node(
                package='explore_lite',
                executable='explore',
                name='explore_node',
                output='screen',
                parameters=[explore_params])]),
    ])
