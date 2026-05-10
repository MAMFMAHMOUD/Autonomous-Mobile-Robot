cmake_minimum_required(VERSION 3.8)
project(slam)



find_package(rf2o_laser_odometry REQUIRED)
find_package(slam_toolbox REQUIRED)
find_package(nav2_map_server REQUIRED)
find_package(tf2_ros REQUIRED)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)


install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}
)


ament_package()
