cmake_minimum_required(VERSION 3.8)
project(monolidar_25d_slam)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

add_executable(scan_25d_mapper_node
  src/scan_25d_mapper_node.cpp
)

target_compile_features(scan_25d_mapper_node PUBLIC cxx_std_17)

ament_target_dependencies(scan_25d_mapper_node
  geometry_msgs
  rclcpp
  sensor_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
  visualization_msgs
)

install(
  TARGETS scan_25d_mapper_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
