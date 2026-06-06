cmake_minimum_required(VERSION 3.5)
project(rc_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  # Use source .idl files directly to avoid rosidl_adapter path parsing
  # issues in workspaces whose absolute path contains non-ASCII characters.
  "msg/DataMCU.idl"
  "msg/DataPC.idl"
  "msg/DataAI.idl"
  "msg/StepCmd.idl"
  "msg/NavGoal.idl"
  "msg/NavStatus.idl"
  "msg/TagDetection.idl"
  "msg/TagDetections.idl"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
