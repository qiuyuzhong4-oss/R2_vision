source install/setup.bash

commands=(
ros2 launch rc_nav_bringup bringup_real.launch.py \
  world:=RC_2026 \
  mode:=nav \
  localization:=gicp \
  lio:=fastlio \
  nav_rviz:=True 
)

for cmd in "${commands[@]}"; do
  gnome-terminal -- bash -c "source install/setup.bash; $cmd; exec bash"
  sleep 0.5
done