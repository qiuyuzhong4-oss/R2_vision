source install/setup.bash

gnome-terminal -- bash -c '
  source install/setup.bash
  ros2 launch rc_nav_bringup bringup_real.launch.py \
    world:=RC_2026 \
    mode:=nav \
    localization:=gicp \
    lio:=fastlio \
    nav_rviz:=True \
    lio_rviz:=True
  exec bash
'
