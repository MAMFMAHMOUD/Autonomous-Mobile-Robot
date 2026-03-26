#!/usr/bin/env python3
"""
Launch RViz visualization for the Yahboom (ROSMASTER) robot.

This launch file sets up the complete visualization environment for the robot,
including robot state publisher, joint state publisher, and RViz2. It handles loading
and processing of URDF/XACRO files and controller configurations.

:author: Addison Sears-Collins
:date: November 20, 2024
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory


# Package name constant — change here if the package is ever renamed
_DESCRIPTION_PKG = "yahboom_rosmaster_description"


def _get_src_config_path(robot_name: str) -> str | None:
    """Resolve the *source-tree* config directory for the given robot.

    Resolution order:
      1. ``ROS2_WS`` environment variable   (e.g. export ROS2_WS=~/my_ws)
      2. ``COLCON_PREFIX_PATH`` — walk from each install prefix up two levels
         to find a co-located ``src/`` directory.
      3. ``AMENT_PREFIX_PATH`` — same heuristic as COLCON_PREFIX_PATH.

    Returns ``None`` when no source directory can be located so callers can
    decide whether to skip the source-side write or raise an error.
    """
    pkg_rel = os.path.join(
        "src", _DESCRIPTION_PKG, _DESCRIPTION_PKG, "config", robot_name
    )

    # 1. Explicit workspace env-var (most reliable)
    ws_env = os.environ.get("ROS2_WS", "").strip()
    if ws_env:
        candidate = os.path.join(os.path.expanduser(ws_env), pkg_rel)
        if os.path.isdir(os.path.dirname(candidate)):  # parent dir must exist
            return candidate

    # 2 & 3. Derive workspace root from prefix paths
    for env_var in ("COLCON_PREFIX_PATH", "AMENT_PREFIX_PATH"):
        prefix_path = os.environ.get(env_var, "").strip()
        if not prefix_path:
            continue
        for prefix in prefix_path.split(":"):
            prefix = prefix.strip()
            if not prefix:
                continue
            # install prefix is typically <ws>/install/<pkg> or <ws>/install
            # walk up until we find a sibling 'src' directory
            candidate_ws = os.path.dirname(prefix)  # one level up
            for _ in range(3):  # try up to three levels
                candidate = os.path.join(candidate_ws, pkg_rel)
                if os.path.isdir(os.path.dirname(candidate)):
                    return candidate
                candidate_ws = os.path.dirname(candidate_ws)

    return None


def process_ros2_controllers_config(context):
    """Process the ROS 2 controller configuration yaml file before loading the URDF.

    This function reads a template configuration file, replaces placeholder values
    with actual configuration, and writes the processed file to both source and
    install directories.

    Args:
        context: Launch context containing configuration values

    Returns:
        list: Empty list as required by OpaqueFunction
    """
    # Get the configuration values
    prefix = LaunchConfiguration("prefix").perform(context)
    robot_name = LaunchConfiguration("robot_name").perform(context)
    enable_odom_tf = LaunchConfiguration("enable_odom_tf").perform(context)

    # --- Install path (always available via ament index) ---
    install_config_path = os.path.join(
        get_package_share_directory(_DESCRIPTION_PKG),
        "config",
        robot_name,
    )

    # --- Source path (best-effort; None when not found) ---
    src_config_path = _get_src_config_path(robot_name)

    # Read the template from the install tree (guaranteed to exist after build)
    template_path = os.path.join(install_config_path, "ros2_controllers_template.yaml")
    with open(template_path, "r", encoding="utf-8") as file:
        template_content = file.read()

    # Apply substitutions
    processed_content = template_content.replace("${prefix}", prefix)
    processed_content = processed_content.replace(
        "enable_odom_tf: true", f"enable_odom_tf: {enable_odom_tf}"
    )

    # Collect write targets; always write to install, optionally to source
    write_targets = [install_config_path]
    if src_config_path is not None:
        write_targets.append(src_config_path)
    else:
        print(
            "[display.launch.py] WARNING: Could not locate the source-tree config "
            f'directory for "{robot_name}". Set the ROS2_WS environment variable '
            "to your workspace root to enable source-side writes. "
            "Writing to the install directory only."
        )

    for config_path in write_targets:
        os.makedirs(config_path, exist_ok=True)
        output_path = os.path.join(config_path, "ros2_controllers.yaml")
        with open(output_path, "w", encoding="utf-8") as file:
            file.write(processed_content)

    return []


# Define the arguments for the XACRO file
ARGUMENTS = [
    DeclareLaunchArgument(
        "robot_name", default_value="rosmaster_x3", description="Name of the robot"
    ),
    DeclareLaunchArgument(
        "prefix", default_value="", description="Prefix for robot joints and links"
    ),
    DeclareLaunchArgument(
        "use_gazebo",
        default_value="false",
        choices=["true", "false"],
        description="Whether to use Gazebo simulation",
    ),
    DeclareLaunchArgument(
        "enable_odom_tf",
        default_value="true",
        choices=["true", "false"],
        description="Enable odometry transform broadcasting via ROS 2 Control",
    ),
]


def generate_launch_description():
    """Generate the launch description for the robot visualization.

    This function sets up all necessary nodes and parameters for visualizing
    the robot in RViz, including:
    - Robot state publisher for broadcasting transforms
    - Joint state publisher for simulating joint movements
    - RViz for visualization

    Returns:
        LaunchDescription: Complete launch description for the visualization setup
    """
    # Define filenames
    urdf_filename = "rosmaster_x3.urdf.xacro"
    rviz_config_filename = "yahboom_rosmaster_description.rviz"

    # Set paths to important files
    pkg_share_description = FindPackageShare(_DESCRIPTION_PKG)
    default_urdf_model_path = PathJoinSubstitution(
        [pkg_share_description, "urdf", "robots", urdf_filename]
    )
    default_rviz_config_path = PathJoinSubstitution(
        [pkg_share_description, "rviz", rviz_config_filename]
    )

    # Launch configuration variables
    jsp_gui = LaunchConfiguration("jsp_gui")
    rviz_config_file = LaunchConfiguration("rviz_config_file")
    urdf_model = LaunchConfiguration("urdf_model")
    use_jsp = LaunchConfiguration("use_jsp")
    use_rviz = LaunchConfiguration("use_rviz")
    use_sim_time = LaunchConfiguration("use_sim_time")

    # Declare the launch arguments
    declare_jsp_gui_cmd = DeclareLaunchArgument(
        name="jsp_gui",
        default_value="true",
        choices=["true", "false"],
        description="Flag to enable joint_state_publisher_gui",
    )

    declare_rviz_config_file_cmd = DeclareLaunchArgument(
        name="rviz_config_file",
        default_value=default_rviz_config_path,
        description="Full path to the RVIZ config file to use",
    )

    declare_urdf_model_path_cmd = DeclareLaunchArgument(
        name="urdf_model",
        default_value=default_urdf_model_path,
        description="Absolute path to robot urdf file",
    )

    declare_use_jsp_cmd = DeclareLaunchArgument(
        name="use_jsp",
        default_value="false",
        choices=["true", "false"],
        description="Enable the joint state publisher",
    )

    declare_use_rviz_cmd = DeclareLaunchArgument(
        name="use_rviz", default_value="true", description="Whether to start RVIZ"
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        name="use_sim_time",
        default_value="false",
        description="Use simulation (Gazebo) clock if true",
    )

    robot_description_content = ParameterValue(
        Command(
            [
                "xacro",
                " ",
                urdf_model,
                " ",
                "robot_name:=",
                LaunchConfiguration("robot_name"),
                " ",
                "prefix:=",
                LaunchConfiguration("prefix"),
                " ",
                "use_gazebo:=",
                LaunchConfiguration("use_gazebo"),
            ]
        ),
        value_type=str,
    )

    # Subscribe to the joint states of the robot, and publish the 3D pose of each link.
    start_robot_state_publisher_cmd = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "robot_description": robot_description_content,
            }
        ],
    )

    # Publish the joint state values for the non-fixed joints in the URDF file.
    start_joint_state_publisher_cmd = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        parameters=[{"use_sim_time": use_sim_time}],
        condition=IfCondition(use_jsp),
    )

    # Depending on gui parameter, either launch joint_state_publisher or joint_state_publisher_gui
    start_joint_state_publisher_gui_cmd = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        name="joint_state_publisher_gui",
        parameters=[{"use_sim_time": use_sim_time}],
        condition=IfCondition(jsp_gui),
    )

    # Launch RViz
    start_rviz_cmd = Node(
        condition=IfCondition(use_rviz),
        package="rviz2",
        executable="rviz2",
        output="screen",
        arguments=["-d", rviz_config_file],
        parameters=[{"use_sim_time": use_sim_time}],
    )

    # Create the launch description and populate
    ld = LaunchDescription(ARGUMENTS)

    # Process the controller configuration before starting nodes
    ld.add_action(OpaqueFunction(function=process_ros2_controllers_config))

    # Declare the launch options
    ld.add_action(declare_jsp_gui_cmd)
    ld.add_action(declare_rviz_config_file_cmd)
    ld.add_action(declare_urdf_model_path_cmd)
    ld.add_action(declare_use_jsp_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(declare_use_sim_time_cmd)

    # Add any actions
    ld.add_action(start_joint_state_publisher_cmd)
    ld.add_action(start_joint_state_publisher_gui_cmd)
    ld.add_action(start_robot_state_publisher_cmd)
    ld.add_action(start_rviz_cmd)

    return ld
