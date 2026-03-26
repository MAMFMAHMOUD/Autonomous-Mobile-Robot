import os
from ament_index_python.packages import get_package_share_directory, get_package_prefix

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.substitutions import Command, LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# ---------------------------------------------------------------------------
# Distro detection — three Gazebo generations
# ---------------------------------------------------------------------------
ROS_DISTRO = os.environ.get("ROS_DISTRO", "jazzy")

if ROS_DISTRO in ("foxy", "galactic"):
    GAZEBO_GENERATION = "classic"
elif ROS_DISTRO == "humble":
    GAZEBO_GENERATION = "ignition"
else:
    GAZEBO_GENERATION = "new"


def generate_launch_description():
    ros_robot_description_dir = get_package_share_directory("ros_robot_description")
    robot_controller_dir = get_package_share_directory("robot_controller")
    ros_robot_description_share = os.path.join(
        get_package_prefix("ros_robot_description"), "share"
    )

    controllers_yaml = os.path.join(
        robot_controller_dir, "config", "robot_controllers.yaml"
    )

    # -----------------------------------------------------------------------
    # Launch arguments
    # -----------------------------------------------------------------------
    use_sim_time_arg = DeclareLaunchArgument(
        name="use_sim_time",
        default_value="true",
        description="Whether to use simulated time or not",
    )

    model_arg = DeclareLaunchArgument(
        name="model",
        default_value=os.path.join(
            ros_robot_description_dir, "urdf", "ros_robot.xacro"
        ),
        description="Absolute path to robot xacro file",
    )

    # -----------------------------------------------------------------------
    # Robot description
    # -----------------------------------------------------------------------
    robot_description = ParameterValue(
        Command(
            [
                "xacro ",
                LaunchConfiguration("model"),
                " gazebo_version:=",
                GAZEBO_GENERATION,
                " use_sim:=true",
            ]
        ),
        value_type=str,
    )

    # -----------------------------------------------------------------------
    # Nodes common to all generations
    # -----------------------------------------------------------------------
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
    )

    # -----------------------------------------------------------------------
    # ros2_control spawners — timer-based to survive slow Gz startup
    #
    # Timeline:
    #   0 s  → Gazebo starts
    #   3 s  → joint_state_broadcaster spawned  (sim is running by now)
    #   6 s  → mecanum_drive_controller spawned (JSB has had time to activate)
    # -----------------------------------------------------------------------
    spawn_jsb = TimerAction(
        period=3.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    "joint_state_broadcaster",
                    "--controller-manager",
                    "/controller_manager",
                    "--controller-manager-timeout",
                    "30",
                ],
                parameters=[{"use_sim_time": True}],
                output="screen",
            )
        ],
    )

    spawn_mecanum = TimerAction(
        period=6.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    "mecanum_drive_controller",
                    "--controller-manager",
                    "/controller_manager",
                    "--controller-manager-timeout",
                    "30",
                ],
                parameters=[{"use_sim_time": True}],
                output="screen",
            )
        ],
    )

    # -----------------------------------------------------------------------
    # CLASSIC — Gazebo 11 (Foxy / Galactic)
    # -----------------------------------------------------------------------
    if GAZEBO_GENERATION == "classic":
        gazebo_ros_dir = get_package_share_directory("gazebo_ros")

        world_file_arg = DeclareLaunchArgument(
            name="world",
            default_value=os.path.join(
                ros_robot_description_dir, "world", "my_world.world"
            ),
        )

        return LaunchDescription(
            [
                world_file_arg,
                use_sim_time_arg,
                model_arg,
                SetEnvironmentVariable(
                    "GAZEBO_MODEL_PATH", ros_robot_description_share
                ),
                robot_state_publisher_node,
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(gazebo_ros_dir, "launch", "gzserver.launch.py")
                    ),
                    launch_arguments={
                        "world": LaunchConfiguration("world"),
                        "extra_gazebo_args": "--ros-args --params-file "
                        + controllers_yaml,
                    }.items(),
                ),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(gazebo_ros_dir, "launch", "gzclient.launch.py")
                    )
                ),
                Node(
                    package="gazebo_ros",
                    executable="spawn_entity.py",
                    arguments=[
                        "-entity",
                        "ros_robot",
                        "-topic",
                        "robot_description",
                        "-z",
                        "0.08",
                    ],
                    output="screen",
                ),
                spawn_jsb,
                spawn_mecanum,
            ]
        )

    # -----------------------------------------------------------------------
    # IGNITION — Fortress (Humble)
    # -----------------------------------------------------------------------
    elif GAZEBO_GENERATION == "ignition":
        ros_ign_gazebo_dir = get_package_share_directory("ros_ign_gazebo")

        world_file_arg = DeclareLaunchArgument(name="world", default_value="empty.sdf")

        bridge = Node(
            package="ros_ign_bridge",
            executable="parameter_bridge",
            arguments=[
                "/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan",
                "/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU",
                "/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock",
            ],
            output="screen",
            parameters=[{"use_sim_time": True}],
        )

        return LaunchDescription(
            [
                world_file_arg,
                use_sim_time_arg,
                model_arg,
                robot_state_publisher_node,
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(
                            ros_ign_gazebo_dir, "launch", "ign_gazebo.launch.py"
                        )
                    ),
                    launch_arguments={
                        "ign_args": [LaunchConfiguration("world"), " -r"]
                    }.items(),
                ),
                Node(
                    package="ros_ign_gazebo",
                    executable="create",
                    arguments=[
                        "-name",
                        "ros_robot",
                        "-topic",
                        "robot_description",
                        "-z",
                        "0.08",
                    ],
                    output="screen",
                ),
                bridge,
                spawn_jsb,
                spawn_mecanum,
            ]
        )

    # -----------------------------------------------------------------------
    # NEW GZ — Harmonic+ (Iron / Jazzy / Rolling)
    # -----------------------------------------------------------------------
    else:
        ros_gz_sim_dir = get_package_share_directory("ros_gz_sim")

        world_file_arg = DeclareLaunchArgument(name="world", default_value="empty.sdf")

        bridge = Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=[
                "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
                "/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
                "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            ],
            output="screen",
            parameters=[{"use_sim_time": True}],
        )

        return LaunchDescription(
            [
                SetEnvironmentVariable(
                    name="GZ_SIM_RESOURCE_PATH",
                    value=os.path.join(
                        get_package_prefix("ros_robot_description"), "share"
                    ),
                ),
                world_file_arg,
                use_sim_time_arg,
                model_arg,
                robot_state_publisher_node,
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(ros_gz_sim_dir, "launch", "gz_sim.launch.py")
                    ),
                    launch_arguments={
                        "gz_args": [LaunchConfiguration("world"), " -r"]
                    }.items(),
                ),
                Node(
                    package="ros_gz_sim",
                    executable="create",
                    arguments=[
                        "-name",
                        "ros_robot",
                        "-topic",
                        "robot_description",
                        "-z",
                        "0.08",  # Lifts robot off ground
                    ],
                    output="screen",
                ),
                bridge,
                spawn_jsb,
                spawn_mecanum,
            ]
        )
