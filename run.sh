#!/usr/bin/env bash

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR" || exit 1

source /opt/ros/humble/setup.bash
source install/setup.bash

gnome-terminal --title="rc_serial_driver" -- bash -lc '
  cd "/home/robofish/桌面/26_R2_version"
  source /opt/ros/humble/setup.bash
  source install/setup.bash
  ros2 launch rc_serial_driver rc_serial_driver.launch.py
  exec bash
'

sleep 0.5

gnome-terminal --title="rc_decision" -- bash -lc '
  cd "/home/robofish/桌面/26_R2_version"
  source /opt/ros/humble/setup.bash
  source install/setup.bash
  ros2 launch rc_decision rc_decision.launch.py
  exec bash
'

sleep 1.0

gnome-terminal --title="mission_start" -- bash -lc '
  cd "/home/robofish/桌面/26_R2_version"
  source /opt/ros/humble/setup.bash
  source install/setup.bash

  mission_cmd_ready=0
  for _ in {1..40}; do
    if ros2 topic info /r2/mission_cmd -v 2>/dev/null | grep -Eq "Subscription count: [1-9]"; then
      mission_cmd_ready=1
      break
    fi
    sleep 0.5
  done

  if [ "$mission_cmd_ready" -eq 1 ]; then
    for _ in {1..5}; do
      ros2 topic pub --once -w 0 /r2/mission_cmd std_msgs/msg/String "{data: start}"
      sleep 0.2
    done
  else
    echo "mission_start: /r2/mission_cmd 没有可用订阅者，未发送 start"
    ros2 node list
    ros2 topic info /r2/mission_cmd -v || true
  fi

  exec bash
'
