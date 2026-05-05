# launch/mecanum_bringup.launch.py
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 1. micro-ROS agent (bridges Arduino ↔ ROS2)
        Node(package='micro_ros_agent', executable='micro_ros_agent',
             arguments=['serial', '--dev', '/dev/ttyUSB0', '-b', '115200']),

        # 2. robot_state_publisher (publishes TF from URDF)
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': your_urdf_string}]),

        # 3. controller_manager (loads mecanum_drive_controller)
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=['mecanum_drive.yaml']),

        # 4. Spawn the controller
        Node(package='controller_manager', executable='spawner',
             arguments=['mecanum_drive_controller']),
    ])
