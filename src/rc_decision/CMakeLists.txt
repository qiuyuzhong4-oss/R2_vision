cmake_minimum_required(VERSION 3.8)
project(rc_decision)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rc_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

set(COMMON_SRC src/common.cpp)
set(COMMON_DEPS
  ament_index_cpp
  rclcpp
  std_msgs
  rc_msgs
  geometry_msgs
)

function(add_decision_executable target source)
  add_executable(${target} ${source} ${ARGN})
  target_include_directories(${target} PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )
  ament_target_dependencies(${target} ${COMMON_DEPS})
  target_link_libraries(${target} yaml-cpp)
  install(TARGETS ${target}
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
endfunction()

add_decision_executable(cmd_vel_sender_node src/cmd_vel_sender_node.cpp)
add_decision_executable(kfs_planner_node src/kfs_planner_node.cpp)
add_decision_executable(step_node src/step_node.cpp ${COMMON_SRC})
add_decision_executable(mission_manager_node src/mission_manager_node.cpp ${COMMON_SRC})
add_decision_executable(route_executor_node src/route_executor_node.cpp ${COMMON_SRC})
add_decision_executable(weapon_head_node src/weapon_head_node.cpp ${COMMON_SRC})
add_decision_executable(merlin_route_adapter_node src/merlin_route_adapter_node.cpp ${COMMON_SRC})

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
