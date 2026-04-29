cmake_minimum_required(VERSION 3.8)
project(monolidar_25d_eval)

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(monolidar_25d_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)

add_executable(evaluation_node src/evaluation_node.cpp)
target_compile_features(evaluation_node PUBLIC cxx_std_17)
ament_target_dependencies(
  evaluation_node
  diagnostic_msgs
  monolidar_25d_msgs
  nav_msgs
  rclcpp
)

install(
  TARGETS evaluation_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/sim_ground_truth_publisher_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
