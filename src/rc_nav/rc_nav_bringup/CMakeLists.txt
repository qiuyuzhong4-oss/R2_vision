cmake_minimum_required(VERSION 3.8)
project(rc_nav_bringup)

if(CMAKE_EXPORT_COMPILE_COMMANDS)
  set(CMAKE_EXPORT_COMPILE_COMMANDS ${CMAKE_EXPORT_COMPILE_COMMANDS})
endif()

find_package(ament_cmake_auto REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
get_filename_component(WORKSPACE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)

add_executable(scan_angle_rotate_node src/scan_angle_rotate.cpp)
ament_target_dependencies(scan_angle_rotate_node rclcpp sensor_msgs)
install(TARGETS scan_angle_rotate_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS
  ${WORKSPACE_ROOT}/scripts/stl_laserscan_node.py
  ${WORKSPACE_ROOT}/scripts/gazebo_model_tf_node.py
  ${WORKSPACE_ROOT}/scripts/real_nav_waypoints.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package(
  INSTALL_TO_SHARE
  launch
  config
  map
  PCD
  rviz
  urdf
  waypoints
)
