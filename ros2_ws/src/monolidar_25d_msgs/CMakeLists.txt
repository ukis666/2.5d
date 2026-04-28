cmake_minimum_required(VERSION 3.8)
project(monolidar_25d_msgs)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

# ROS 2 Jazzy's default helper reads this generated tuple file without an
# explicit encoding, which can truncate non-ASCII workspace paths.
function(rosidl_adapt_interfaces idl_var arguments_file)
  cmake_parse_arguments(ARG "" "TARGET" "" ${ARGN})
  if(ARG_UNPARSED_ARGUMENTS)
    message(FATAL_ERROR "rosidl_adapt_interfaces() called with unused arguments: ${ARG_UNPARSED_ARGUMENTS}")
  endif()

  find_package(Python3 REQUIRED COMPONENTS Interpreter)

  set(idl_output "${CMAKE_CURRENT_BINARY_DIR}/rosidl_adapter/${ARG_TARGET}.idls")
  set(cmd
    "${Python3_EXECUTABLE}" -m rosidl_adapter
    --package-name ${PROJECT_NAME}
    --arguments-file "${arguments_file}"
    --output-dir "${CMAKE_CURRENT_BINARY_DIR}/rosidl_adapter/${PROJECT_NAME}"
    --output-file "${idl_output}")
  execute_process(
    COMMAND ${cmd}
    OUTPUT_QUIET
    ERROR_VARIABLE error
    RESULT_VARIABLE result
  )
  if(NOT result EQUAL 0)
    string(REPLACE ";" " " cmd_str "${cmd}")
    message(FATAL_ERROR "execute_process(${cmd_str}) returned error code ${result}:\n${error}")
  endif()

  file(STRINGS "${idl_output}" idl_tuples ENCODING UTF-8)

  set(${idl_var} ${idl_tuples} PARENT_SCOPE)
endfunction()

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Detection2D.msg"
  "msg/Detection2DArray.msg"
  "msg/SemanticObservation.msg"
  "msg/SemanticObject.msg"
  "msg/SemanticObjectArray.msg"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
