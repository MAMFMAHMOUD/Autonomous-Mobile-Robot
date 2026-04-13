from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="gy87_imu",
                executable="imu_publisher",
                name="gy87_publisher",
                output="screen",
            ),
            Node(
                package="imu_filter_madgwick",
                executable="imu_filter_madgwick_node",
                name="madgwick_filter",
                parameters=[
                    {
                        "use_mag": True,
                        "publish_tf": True,
                        "world_frame": "enu",
                        "gain": 0.1,
                    }
                ],
                remappings=[
                    ("/imu/data_raw", "/imu/raw"),
                    ("/imu/mag", "/imu/mag"),
                    ("/imu/data", "/imu/filtered"),
                ],
            ),
        ]
    )
