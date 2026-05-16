from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    # replace the icons_dir_arg default_value:
    icons_dir_arg = DeclareLaunchArgument(
        "icons_dir",
        default_value=os.path.join(
            get_package_share_directory("oled_animations"), "icons"
        ),
        description="Path to the icons directory",
    )
    threshold_arg = DeclareLaunchArgument(
        "threshold",
        default_value="110",
        description="1-bit brightness threshold 0-255",
    )
    size_arg = DeclareLaunchArgument(
        "size",
        default_value="56",
        description="Render square side in pixels (max 64)",
    )
    fps_arg = DeclareLaunchArgument(
        "default_fps",
        default_value="0.0",
        description="Override FPS (0 = use animation native FPS)",
    )
    driver_arg = DeclareLaunchArgument(
        "oled_driver",
        default_value="ssd1306",
        description="OLED controller: 'ssd1306' (0.96\") or 'sh1106' (1.3\")",
    )

    oled_node = Node(
        package="oled_animations",
        executable="oled_node",
        name="oled_node",
        output="screen",
        parameters=[
            {
                "icons_dir":    LaunchConfiguration("icons_dir"),
                "threshold":    LaunchConfiguration("threshold"),
                "size":         LaunchConfiguration("size"),
                "default_fps":  LaunchConfiguration("default_fps"),
                "oled_driver":  LaunchConfiguration("oled_driver"),
            }
        ],
    )

    return LaunchDescription(
        [
            icons_dir_arg,
            threshold_arg,
            size_arg,
            fps_arg,
            driver_arg,
            oled_node,
        ]
    )
