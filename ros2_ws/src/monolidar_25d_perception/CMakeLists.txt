cmake_minimum_required(VERSION 3.8)
project(monolidar_25d_perception)

find_package(ament_cmake REQUIRED)

install(
  PROGRAMS scripts/dummy_detector_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
