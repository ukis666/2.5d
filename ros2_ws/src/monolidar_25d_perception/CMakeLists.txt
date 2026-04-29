cmake_minimum_required(VERSION 3.8)
project(monolidar_25d_perception)

find_package(ament_cmake REQUIRED)

install(
  PROGRAMS
    monolidar_25d_perception/detector_aggregator_node.py
    monolidar_25d_perception/yolo_detector_node.py
    scripts/color_surface_detector_node.py
    scripts/dummy_detector_node.py
    scripts/oracle_detector_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  FILES
    scripts/class_normalization.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
