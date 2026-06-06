cmake_minimum_required(VERSION 3.8)
project(rc_serial_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rc_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(rc_serial_driver_component SHARED
  src/rc_serial_driver.cpp
  src/crc.cpp
  src/serial_port.cpp
)

target_include_directories(rc_serial_driver_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(rc_serial_driver_component
  geometry_msgs
  rclcpp
  rclcpp_components
  rc_msgs
  sensor_msgs
  std_msgs
  tf2_ros
)

rclcpp_components_register_node(rc_serial_driver_component
  PLUGIN "rc_serial_driver::RCSerialDriver"
  EXECUTABLE rc_serial_driver
)

install(TARGETS rc_serial_driver_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
