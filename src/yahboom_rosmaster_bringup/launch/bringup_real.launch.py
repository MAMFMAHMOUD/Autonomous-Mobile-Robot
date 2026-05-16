#!/usr/bin/env python3
"""
bringup_real.launch.py  —  yahboom_rosmaster_bringup
─────────────────────────────────────────────────────
Launch arguments
────────────────
  serial_port      — ESP32 USB serial device          (default: auto-detected)
  with_encoders    — fuse wheel encoder odom into EKF (default: true)
  with_imu         — enable GY-87 IMU + Madgwick + IMU fusion in EKF
                                                       (default: true)
  with_lidar_odom  — fuse /odom_rf2o laser odom into EKF
                     requires slam_unified.launch.py running separately
                                                       (default: false)
  use_sim_time     — always false for real hardware
"""

import os
import glob
import time

def find_esp32_port() -> str:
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
from launch.actions import (
    DeclareLaunchArgument, TimerAction, OpaqueFunction
)
from launch.conditions import IfCondition, UnlessCondition
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory as _gpsd


# ── EKF param builder (called at launch time via OpaqueFunction) ───────────────
def build_ekf_node(context, *args, **kwargs):
    """
    Reads the three odometry-source flags from the launch context and builds
    an EKF node with exactly the sources that are enabled.
    """
    remote_slam     = context.launch_configurations.get('remote_slam',     'false') == 'true'
    with_encoders   = context.launch_configurations.get('with_encoders',   'true') == 'true'
    with_imu        = context.launch_configurations.get('with_imu',        'true') == 'true'
    with_lidar_odom = context.launch_configurations.get('with_lidar_odom', 'false') == 'true'

    # Remote SLAM mode: use dedicated yaml, ignore individual source flags
    if remote_slam:
        ekf_yaml = os.path.join(
            _gpsd('yahboom_rosmaster_localization'),
            'config', 'ekf_remote_processing.yaml')
        print('[bringup] EKF ← ekf_remote_processing.yaml (remote SLAM mode, 15 Hz, 3 sources)')
        return [TimerAction(
            period=4.0,
            actions=[Node(
                package='robot_localization',
                executable='ekf_node',
                name='ekf_filter_node',
                output='screen',
                parameters=[ekf_yaml, {'use_sim_time': False}],
            )]
        )]

    # EKF only makes sense with at least one source
    ekf_needed = with_encoders or with_imu or with_lidar_odom
    if not ekf_needed:
        print('[bringup] WARNING: all odometry sources disabled — EKF will not start.')
        return []

    # ── Base params ────────────────────────────────────────────────────────────
    p = {
        'frequency':        10.0,   # 10 Hz — safe for Pi 4 with 3 sources
        'two_d_mode':       True,
        'publish_tf':       True,
        'map_frame':        'map',
        'odom_frame':       'odom',
        'base_link_frame':  'base_footprint',
        'world_frame':      'odom',
    }

    source_idx = 0   # odom0, odom1, ... assigned dynamically

    # ── Encoder odometry ───────────────────────────────────────────────────────
    if with_encoders:
        k = f'odom{source_idx}'
        p[k]                      = '/mecanum_drive_controller/odom'
        p[f'{k}_config']          = [
            False, False, False,
            False, False, False,
            True,  True,  False,
            False, False, True,
            False, False, False,
        ]
        p[f'{k}_differential']    = False
        p[f'{k}_relative']        = True
        source_idx += 1
        print(f'[bringup] EKF odom{source_idx-1} ← wheel encoders')

    # ── Laser odometry (rf2o) ──────────────────────────────────────────────────
    if with_lidar_odom:
        k = f'odom{source_idx}'
        p[k]                      = '/odom_rf2o'
        p[f'{k}_config']          = [
            False, False, False,
            False, False, False,
            True,  True,  False,
            False, False, True,
            False, False, False,
        ]
        p[f'{k}_differential']    = False
        p[f'{k}_relative']        = True
        source_idx += 1
        print(f'[bringup] EKF odom{source_idx-1} ← laser rf2o')

    # ── IMU ────────────────────────────────────────────────────────────────────
    if with_imu:
        p['imu0']                                  = '/imu/data'
        p['imu0_config']                           = [
            False, False, False,
            False, False, False,
            False, False, False,
            False, False, True,
            True,  True,  False,
        ]
        p['imu0_differential']                     = False
        p['imu0_relative']                         = False
        p['imu0_remove_gravitational_acceleration'] = True
        print('[bringup] EKF imu0  ← GY-87 IMU')

    ekf_node = TimerAction(
        period=4.0,
        actions=[Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[p, {'use_sim_time': False}],
        )]
    )
    return [ekf_node]


# ── Main launch description ────────────────────────────────────────────────────
def generate_launch_description():

    desc_pkg = FindPackageShare('yahboom_rosmaster_description').find(
        'yahboom_rosmaster_description'
    )

    urdf_file        = os.path.join(desc_pkg, 'urdf', 'robots', 'rosmaster_x3.urdf.xacro')
    controllers_yaml = os.path.join(desc_pkg, 'config', 'rosmaster_x3', 'ros2_controllers.yaml')

    import xacro
    robot_description_str = xacro.process_file(
        urdf_file, mappings={'use_gazebo': 'false'}
    ).toxml()

    # ── Launch arguments ───────────────────────────────────────────────────────
    args = [
        DeclareLaunchArgument(
            'serial_port',
            default_value=find_esp32_port(),
            description='USB serial port for the ESP32',
        ),
        DeclareLaunchArgument(
            'with_encoders',
            default_value='true',
            description='Fuse wheel encoder odometry into EKF.',
        ),
        DeclareLaunchArgument(
            'with_imu',
            default_value='true',
            description='Enable GY-87 IMU + Madgwick filter + IMU fusion in EKF.',
        ),
        DeclareLaunchArgument(
            'with_lidar_odom',
            default_value='false',
            description=(
                'Fuse /odom_rf2o laser odometry into EKF. '
                'Requires slam_unified.launch.py running separately.'
            ),
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Always false for real hardware.',
        ),
    ]

    with_imu        = LaunchConfiguration('with_imu')
    with_encoders   = LaunchConfiguration('with_encoders')

    # EKF is needed whenever any source is enabled
    ekf_enabled = PythonExpression([
        "'true' if ('true' in '", with_encoders, "' or "
        "'true' in '", with_imu, "' or "
        "'true' in '", LaunchConfiguration('with_lidar_odom'), "') else 'false'"
    ])

    # ── Nodes ──────────────────────────────────────────────────────────────────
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

    _control_base_params = [
        {'robot_description': robot_description_str},
        controllers_yaml,
        {'use_sim_time': False},
    ]

    # EKF off → controller owns odom TF
    ros2_control_no_ekf = Node(
        package='controller_manager',
        executable='ros2_control_node',
        name='controller_manager',
        output='screen',
        parameters=_control_base_params + [
            {'mecanum_drive_controller': {'ros__parameters': {'enable_odom_tf': True}}},
        ],
        remappings=[('/mecanum_drive_controller/tf_odometry', '/tf')],
        condition=UnlessCondition(ekf_enabled),
    )

    # EKF on → EKF owns odom TF
    ros2_control_with_ekf = Node(
        package='controller_manager',
        executable='ros2_control_node',
        name='controller_manager',
        output='screen',
        parameters=_control_base_params + [
            {'mecanum_drive_controller': {'ros__parameters': {'enable_odom_tf': False}}},
        ],
        remappings=[('/mecanum_drive_controller/tf_odometry', '/tf')],
        condition=IfCondition(ekf_enabled),
    )

    delayed_spawners = TimerAction(period=3.0, actions=[
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['mecanum_drive_controller', '--controller-manager', '/controller_manager'],
            output='screen',
        ),
    ])

    # IMU nodes — only when with_imu:=true
    imu_node = Node(
        package='gy87_imu',
        executable='imu_publisher',
        name='gy87_publisher',
        output='screen',
        remappings=[('imu/raw', 'imu/data_raw')],
        condition=IfCondition(with_imu),
    )

    imu_filter_node = Node(
        package='imu_filter_madgwick',
        executable='imu_filter_madgwick_node',
        name='madgwick_filter',
        output='screen',
        parameters=[{'use_mag': True, 'publish_tf': False, 'use_sim_time': False}],
        condition=IfCondition(with_imu),
    )

    cmd_vel_relay = Node(
        package='yahboom_rosmaster_bringup',
        executable='cmd_vel_relay.py',
        name='cmd_vel_relay',
        output='screen',
    )

    return LaunchDescription([
        *args,
        robot_state_publisher,
        ros2_control_no_ekf,
        ros2_control_with_ekf,
        delayed_spawners,
        imu_node,
        imu_filter_node,
        cmd_vel_relay,
        OpaqueFunction(function=build_ekf_node),  # EKF built dynamically
    ])
