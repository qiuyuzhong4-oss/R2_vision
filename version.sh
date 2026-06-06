#!/usr/bin/env bash

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR" || exit 1

source /opt/ros/humble/setup.bash
source install/setup.bash

gnome-terminal --title="rc_camera_driver" -- bash -lc "
  cd '$SCRIPT_DIR'
  source /opt/ros/humble/setup.bash
  source install/setup.bash

  export ROS_LOG_DIR=\"\$PWD/log/ros\"
  mkdir -p \"\$ROS_LOG_DIR\"

  ros2 launch rc_camera_driver camera_detection.launch.py \
    enable_camera1:=true \
    enable_camera2:=true \
    camera1_serial:=815412071298 \
    camera2_serial:=151222077369 \
    fps:=30 \
    camera_wait_ms:=15 \
    poll_attempts:=8 \
    inference_hz:=20.0 \
    round_robin_cameras:=false \
    show_debug:=true \
    enable_kfs_model:=true \
    enable_weapon_model:=true

  exec bash
"
