"""
car_controller.launch.py
------------------------
يشغّل الـ 3 nodes مع بعض.

استخدام:
  ros2 launch rc_car_controller car_controller.launch.py
  ros2 launch rc_car_controller car_controller.launch.py serial_port:=/dev/ttyACM0
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ── Launch Arguments ──────────────────────────────────────────────────
    serial_port_arg = DeclareLaunchArgument(
        'serial_port', default_value='/dev/ttyUSB0',
        description='Serial port for ESP32 (e.g. /dev/ttyUSB0 or /dev/ttyACM0)')

    initial_mode_arg = DeclareLaunchArgument(
        'initial_mode', default_value='0',
        description='Initial mode: 0=RC, 1=AUTO')

    # ── Nodes ─────────────────────────────────────────────────────────────
    rc_reader_node = Node(
        package='rc_car_controller',
        executable='rc_reader_node',
        name='rc_reader_node',
        parameters=[{
            'gpio_ch1_steering':  18,
            'gpio_ch2_throttle':  23,
            'gpio_ch5_mode':      24,
            'max_linear_speed':   1.0,
            'max_angular_speed':  2.0,
            'publish_rate':       50.0,
            'mode_threshold':     1700,
        }],
        output='screen',
    )

    mode_manager_node = Node(
        package='rc_car_controller',
        executable='mode_manager_node',
        name='mode_manager_node',
        parameters=[{
            'initial_mode':           LaunchConfiguration('initial_mode'),
            'cmd_vel_timeout':        0.5,
            'rc_cmd_timeout':         0.5,
            'safety_stop_on_timeout': True,
        }],
        output='screen',
    )

    serial_bridge_node = Node(
        package='rc_car_controller',
        executable='serial_bridge_node',
        name='serial_bridge_node',
        parameters=[{
            'serial_port':       LaunchConfiguration('serial_port'),
            'baud_rate':         115200,
            'max_linear_speed':  1.0,
            'max_angular_speed': 2.0,
        }],
        output='screen',
    )

    return LaunchDescription([
        serial_port_arg,
        initial_mode_arg,
        rc_reader_node,
        mode_manager_node,
        serial_bridge_node,
    ])
