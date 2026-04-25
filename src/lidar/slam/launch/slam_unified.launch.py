import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # المسارات
    slam_pkg_path = get_package_share_directory('slam')
    default_config_path = os.path.join(slam_pkg_path, 'config', 'my_slam_params.yaml')

    # تعريف الـ Arguments
    use_sim_time = LaunchConfiguration("use_sim_time")
    slam_config = LaunchConfiguration("slam_config")

    # تحديد عقد الـ Lifecycle (لإدارة خادم حفظ الخريطة)
    lifecycle_nodes = ["map_saver_server"]

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false"
    )

    slam_config_arg = DeclareLaunchArgument(
        "slam_config",
        default_value=default_config_path,
        description="Full path to slam yaml file to load"
    )
    
    # عقدة حفظ الخريطة من Nav2
    nav2_map_saver = Node(
        package="nav2_map_server",
        executable="map_saver_server",
        name="map_saver_server",
        output="screen",
        parameters=[
            {"save_map_timeout": 5.0},
            {"use_sim_time": use_sim_time},
            {"free_thresh_default": 0.196}, # تم تصحيح الخطأ هنا من comma إلى colon
            {"occupied_thresh_default": 0.65},
        ],
    )
    
    # عقدة الـ SLAM (تم اختيار async لأنها الأفضل لحالة الحساس الوحيد)
    slam_toolbox = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        parameters=[
            slam_config,
            {"use_sim_time": use_sim_time},
        ],
    )

    # مدير دورة حياة العقد (ضروري لكي يعمل الـ map_saver)
    nav2_lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_slam",
        output="screen",
        parameters=[
            {"node_names": lifecycle_nodes},
            {"use_sim_time": use_sim_time},
            {"autostart": True}
        ],
    )

    # التحويلات الثابتة (TF)
    tf_odom_to_base = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        output='screen',
        arguments=['0', '0', '0', '0', '0', '0', 'odom', 'base_link']
    )

    tf_base_to_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        output='screen',
        arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'laser']
    )

    # تجميع كل العقد في القائمة النهائية
    return LaunchDescription([
        use_sim_time_arg,
        slam_config_arg,
        tf_odom_to_base,
        tf_base_to_laser,
        slam_toolbox,
        nav2_map_saver,
        nav2_lifecycle_manager,
    ])
