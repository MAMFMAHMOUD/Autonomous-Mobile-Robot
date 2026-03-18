import os
from ament_index_python.packages import get_package_share_directory, get_package_prefix

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.substitutions import Command, LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# ---------------------------------------------------------------------------
# Distro detection — three Gazebo generations:
#
#   classic    foxy, galactic        → Gazebo 11    (gazebo_ros)
#   ignition   humble                → Ign Fortress (ros_ign_gazebo / ros_ign_bridge)
#   new        iron, jazzy, rolling  → Gz Harmonic+ (ros_gz_sim   / ros_gz_bridge)
#
# ---------------------------------------------------------------------------

ROS_DISTRO = os.environ.get('ROS_DISTRO', 'jazzy')

if ROS_DISTRO in ("foxy", "galactic"):
    GAZEBO_GENERATION = "classic"
elif ROS_DISTRO == "humble":
    GAZEBO_GENERATION = "ignition"
else:  # iron, jazzy, rolling
    GAZEBO_GENERATION = "new"


def generate_launch_description():
    ros_robot_description_dir = get_package_share_directory('ros_robot_description')
    ros_robot_description_share = os.path.join(
        get_package_prefix('ros_robot_description'), 'share'
    )

    # -----------------------------------------------------------------------
    # Launch arguments
    # -----------------------------------------------------------------------
    use_sim_time_arg = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='true',
        description='Whether to use simulated time or not'
    )

    model_arg = DeclareLaunchArgument(
        name='model',
        default_value=os.path.join(ros_robot_description_dir, 'urdf', 'ros_robot.xacro'),
        description='Absolute path to robot xacro file'
    )

    # -----------------------------------------------------------------------
    # Robot description — pass gazebo_version so xacro picks the right
    # plugin file (ros_robot_gazebo_classic / _ignition / _gz.xacro)
    # -----------------------------------------------------------------------
    robot_description = ParameterValue(
        Command(
            [
                "xacro ",
                LaunchConfiguration("model"),
                " gazebo_version:=",
                GAZEBO_GENERATION,
            ]
        ),
        value_type=str,
    )

    # -----------------------------------------------------------------------
    # Nodes common to all three Gazebo generations
    # -----------------------------------------------------------------------
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }]
    )

    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        parameters=[{'use_sim_time': True}]
    )

    # -----------------------------------------------------------------------
    # CLASSIC — Gazebo 11 via gazebo_ros  (Foxy / Galactic)
    # -----------------------------------------------------------------------
    if GAZEBO_GENERATION == "classic":
        gazebo_ros_dir = get_package_share_directory('gazebo_ros')

        world_file_arg = DeclareLaunchArgument(
            name="world",
            default_value=os.path.join(
                ros_robot_description_dir, "world", "my_world.world"
            ),
            description="Absolute path to the Gazebo world file",
        )

        # Make meshes / models visible to Gazebo Classic
        env_var = SetEnvironmentVariable('GAZEBO_MODEL_PATH', ros_robot_description_share)

        start_gazebo_server = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_ros_dir, 'launch', 'gzserver.launch.py')
            ),
            launch_arguments={'world': LaunchConfiguration('world')}.items()
        )

        start_gazebo_client = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_ros_dir, 'launch', 'gzclient.launch.py')
            )
        )

        spawn_robot = Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=['-entity', 'ros_robot', '-topic', 'robot_description'],
            output='screen',
            parameters=[{'use_sim_time': True}]
        )

        # Classic: sensors publish directly as ROS topics via libgazebo_ros_*
        # plugins — no bridge needed.
        return LaunchDescription(
            [
                world_file_arg,
                use_sim_time_arg,
                model_arg,
                env_var,
                robot_state_publisher_node,
                joint_state_publisher_node,
                start_gazebo_server,
                start_gazebo_client,
                spawn_robot,
            ]
        )

    # -----------------------------------------------------------------------
    # IGNITION — Ignition Fortress via ros_ign_*  (Humble)
    # -----------------------------------------------------------------------
    elif GAZEBO_GENERATION == "ignition":
        ros_ign_gazebo_dir = get_package_share_directory("ros_ign_gazebo")

        world_file_arg = DeclareLaunchArgument(
            name="world",
            default_value="empty.sdf",
            description="Ignition world name or path (.sdf)",
        )

        start_gazebo = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ros_ign_gazebo_dir, "launch", "ign_gazebo.launch.py")
            ),
            launch_arguments={"ign_args": LaunchConfiguration("world")}.items(),
        )

        spawn_robot = Node(
            package="ros_ign_gazebo",
            executable="create",
            arguments=[
                "-name",
                "ros_robot",
                "-topic",
                "robot_description",
            ],
            output="screen",
            parameters=[{"use_sim_time": True}],
        )

        # Bridge: direction key:
        #   [  →  gz/ign → ROS  (sensor output, odometry, clock)
        #   ]  →  ROS → gz/ign  (commands)
        bridge = Node(
            package="ros_ign_bridge",
            executable="parameter_bridge",
            arguments=[
                "/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan",
                "/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU",
                "/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry",
                "/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist",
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
                joint_state_publisher_node,
                start_gazebo,
                spawn_robot,
                bridge,
            ]
        )

    # -----------------------------------------------------------------------
    # NEW GZ — Gazebo Harmonic+ via ros_gz_*  (Iron / Jazzy / Rolling)
    # -----------------------------------------------------------------------
    else:
        ros_gz_sim_dir = get_package_share_directory("ros_gz_sim")

        world_file_arg = DeclareLaunchArgument(
            name="world",
            default_value="empty.sdf",
            description="Gz world name or path (.sdf)",
        )

        start_gazebo = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ros_gz_sim_dir, "launch", "gz_sim.launch.py")
            ),
            launch_arguments={"gz_args": LaunchConfiguration("world")}.items(),
        )

        spawn_robot = Node(
            package="ros_gz_sim",
            executable="create",
            arguments=[
                "-name",
                "ros_robot",
                "-topic",
                "robot_description",
            ],
            output="screen",
            parameters=[{"use_sim_time": True}],
        )

        # Bridge: direction key:
        #   [  →  gz → ROS  (sensor output, odometry, clock)
        #   ]  →  ROS → gz  (commands)
        bridge = Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=[
                "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
                "/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
                "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
                "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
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
                joint_state_publisher_node,
                start_gazebo,
                spawn_robot,
                bridge,
            ]
        )
