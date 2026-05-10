import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    slam_pkg_path = get_package_share_directory('slam')
    slam_config = os.path.join(slam_pkg_path, 'config', 'my_slam_params1.yaml')

    # نود rf2o - حساب الحركة من الليزر
    rf2o_node = Node(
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
    )

    # نود SLAM Toolbox - رسم الخريطة
    slam_toolbox = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output='screen',
        parameters=[
            slam_config, 
            {'use_sim_time': False}           
        ]
    )

    # تحويل ثابت للحساس (Laser) بالنسبة لجسم الروبوت
    tf_base_to_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'laser'] 
    )

    return LaunchDescription([
        rf2o_node,
        slam_toolbox,
        tf_base_to_laser
    ])
