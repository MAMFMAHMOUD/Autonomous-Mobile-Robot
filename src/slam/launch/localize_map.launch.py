import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # تأكدي أن المسار يطابق مكان ملف الخريطة الحقيقي
    map_file = '/home/aisha/Lidar/src/slam/maps/my_map.yaml'

    return LaunchDescription([
        
        # 1. RF2O Laser Odometry
        Node(
            package='rf2o_laser_odometry',
            executable='rf2o_laser_odometry_node',
            name='rf2o_laser_odometry',
            output='screen',
            parameters=[{
                'laser_scan_topic': '/scan',
                'odom_topic': '/odom',
                'publish_tf': True,
                'base_frame_id': 'base_link',
                'odom_frame_id': 'odom',
                'init_pose_from_topic': '',
                'freq': 10.0
            }],
        ),

        # 2. AMCL (تم حذف nav2_yaml لأنه غير معرف)
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'min_particles': 500,
                'max_particles': 2000,
                'alpha1': 0.2,
                'alpha2': 0.2,
                'alpha3': 0.2,
                'alpha4': 0.2,
            }]
        ),
        
        # 3. Map Server
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{
                'yaml_filename': map_file, 
                'durability': 'transient_local'
            }]
        ),

        # 4. Lifecycle Manager (لتفعيل map_server و amcl معاً)
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            output='screen',
            parameters=[{
                'autostart': True, 
                'node_names': ['map_server', 'amcl']
            }]
        ),
        
        # 5. Static TF
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'laser']
        )
    ])