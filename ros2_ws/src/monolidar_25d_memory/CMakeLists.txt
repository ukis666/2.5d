cmake_minimum_required(VERSION 3.8)
project(monolidar_25d_memory)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(monolidar_25d_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

add_executable(semantic_memory_node src/semantic_memory_node.cpp)
target_compile_features(semantic_memory_node PUBLIC cxx_std_17)
ament_target_dependencies(
  semantic_memory_node
  monolidar_25d_msgs
  rclcpp
  std_msgs
  visualization_msgs
)

add_executable(semantic_25d_renderer_node src/semantic_25d_renderer_node.cpp)
target_compile_features(semantic_25d_renderer_node PUBLIC cxx_std_17)
ament_target_dependencies(
  semantic_25d_renderer_node
  geometry_msgs
  monolidar_25d_msgs
  rclcpp
  sensor_msgs
  std_msgs
  visualization_msgs
)

install(
  TARGETS
    semantic_memory_node
    semantic_25d_renderer_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
