cmake_minimum_required(VERSION 3.8)
project(rc_camera_driver)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  src/camera_detection_node.py
  src/list_camera_serials.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES
  driver/realsense_camera.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(DIRECTORY model/
  DESTINATION share/${PROJECT_NAME}/model
)

ament_package()
