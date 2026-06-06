#!/usr/bin/env bash
# bringup.sh - 实机启动入口(合并自 nav.sh / run.sh / version.sh)
#
# 用法:
#   ./bringup.sh nav            启动导航(等同原 nav.sh)
#   ./bringup.sh mission        启动串口+决策+发送 mission start(等同原 run.sh)
#   ./bringup.sh camera         启动相机检测(等同原 version.sh)
#
# 选项:
#   --no-gnome    不开 gnome-terminal,直接后台运行
#                 适合 SSH 到无显示器 NUC 时使用(地图文件是否存在与此无关)
#
# 示例:
#   ./bringup.sh nav
#   ./bringup.sh mission
#   ./bringup.sh --no-gnome nav        # 无桌面环境后台跑
#
# 注意: 原 nav.sh / run.sh / version.sh 已保留,本文件是新的统一入口。

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR" || exit 1

USE_GNOME=1
mode=""

# 启动窗口标题(仅在 gnome-terminal 模式下显示在终端标题栏,
# --no-gnome 模式下被忽略,只 echo 到 stdout 当日志标记)
TITLE_NAV="rc_nav"
TITLE_SERIAL="rc_serial_driver"
TITLE_DECISION="rc_decision"
TITLE_MISSION="mission_start"
TITLE_CAMERA="rc_camera_driver"

for arg in "$@"; do
  case "$arg" in
    --no-gnome) USE_GNOME=0 ;;
    nav|mission|camera|help|--help|-h) mode="$arg" ;;
    *)
      echo "未知参数: $arg" >&2
      echo "用法: $0 [--no-gnome] {nav|mission|camera}" >&2
      exit 1
      ;;
  esac
done

mode="${mode:-help}"

if [ "$USE_GNOME" -eq 1 ] && ! command -v gnome-terminal >/dev/null 2>&1; then
  echo "警告: gnome-terminal 不存在,自动回退到 --no-gnome 模式" >&2
  USE_GNOME=0
fi

# 在子 shell 中跑一段 ROS 命令。带标题时走 gnome-terminal,否则后台。
# 用法: run_in_terminal "窗口标题" "ros2 ..." ...
run_in_terminal() {
  local title="$1"; shift
  if [ "$USE_GNOME" -eq 1 ]; then
    gnome-terminal --title="$title" -- bash -lc "
      cd '$SCRIPT_DIR'
      source /opt/ros/humble/setup.bash
      source install/setup.bash
      $*
      exec bash
    "
  else
    (
      cd "$SCRIPT_DIR"
      source /opt/ros/humble/setup.bash
      source install/setup.bash
      "$@"
    ) &
    echo "[$title] PID=$! 已在后台启动"
  fi
}

case "$mode" in
  help|--help|-h)
    cat <<'EOF'
bringup.sh - 实机启动入口(合并自 nav.sh / run.sh / version.sh)

用法:
  ./bringup.sh nav            启动导航(等同原 nav.sh)
  ./bringup.sh mission        启动串口+决策+发送 mission start(等同原 run.sh)
  ./bringup.sh camera         启动相机检测(等同原 version.sh)

选项:
  --no-gnome    不开 gnome-terminal,直接后台运行
                适合 SSH 到无显示器 NUC 时使用
                (地图文件是否存在与此无关)

注意: 原 nav.sh / run.sh / version.sh 已保留,本文件是新的统一入口。
EOF
    ;;


  nav)
    run_in_terminal "$TITLE_NAV" \
      ros2 launch rc_nav_bringup bringup_real.launch.py \
        world:=RC_2026 mode:=nav localization:=gicp lio:=fastlio \
        nav_rviz:=True lio_rviz:=True
    ;;

  mission)
    run_in_terminal "$TITLE_SERIAL" \
      ros2 launch rc_serial_driver rc_serial_driver.launch.py
    sleep 0.5
    run_in_terminal "$TITLE_DECISION" \
      ros2 launch rc_decision rc_decision.launch.py
    sleep 1.0
    run_in_terminal "$TITLE_MISSION" bash -c '
      cd "'"$SCRIPT_DIR"'"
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
        echo "mission_start: /r2/mission_cmd 没有可用订阅者,未发送 start"
        ros2 node list
        ros2 topic info /r2/mission_cmd -v || true
      fi
    '
    ;;

  camera)
    run_in_terminal "$TITLE_CAMERA" \
      ros2 launch rc_camera_driver camera_detection.launch.py \
        enable_camera1:=true enable_camera2:=true \
        camera1_serial:=815412071298 camera2_serial:=151222077369 \
        fps:=30 camera_wait_ms:=15 poll_attempts:=8 inference_hz:=20.0 \
        round_robin_cameras:=false show_debug:=true \
        enable_kfs_model:=true enable_weapon_model:=true
    ;;

esac
