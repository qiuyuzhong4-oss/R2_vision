#!/usr/bin/env python3
"""
bringup.launch.py — 一体化启动文件 (rc_camera_driver 包内)

启动顺序:
  1. calibration_node (副进程) — 订阅/data_mcu, 发布TF变换
  2. detection_node   (主进程) — 双相机YOLO + TF坐标变换 → /detected_objects

前置条件:
  - 导航系统已启动 (bringup_real.launch.py, 提供 map→base_link TF)
  - rc_serial_driver 已启动 (提供 /data_mcu 话题, 订阅 /detected_objects_info)
  - D435相机已连接

数据流:
  D435 → detection_node → /detected_objects_info → rc_serial_driver → MCU (0x21)
  MCU → rc_serial_driver → /data_mcu → calibration_node → TF广播

用法:
  ros2 launch rc_camera_driver bringup.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()

    # 设置 librealsense2 库路径
    ld.add_action(SetEnvironmentVariable(
        name='LD_LIBRARY_PATH',
        value='/opt/ros/humble/lib/x86_64-linux-gnu:' + os.environ.get('LD_LIBRARY_PATH', '')
    ))

    pkg_share = get_package_share_directory('rc_camera_driver')
    grid_kfs_params = os.path.join(pkg_share, 'config', 'grid_kfs_params.yaml')

    enable_detection_node = LaunchConfiguration('enable_detection_node')
    enable_grid_kfs = LaunchConfiguration('enable_grid_kfs')

    # 相机序号配置
    camera1_serial = LaunchConfiguration('camera1_serial')
    camera2_serial = LaunchConfiguration('camera2_serial')

    ld.add_action(DeclareLaunchArgument(
        'enable_detection_node',
        default_value='True',
        description='Start YOLO detection_node.',
    ))
    ld.add_action(DeclareLaunchArgument(
        'enable_grid_kfs',
        default_value='False',
        description='Start LiDAR 3x3 grid + KFS color detector.',
    ))
    ld.add_action(DeclareLaunchArgument(
        'camera1_serial',
        default_value='',
        description='Serial number of camera1 (云台相机). 运行 list_camera_serials.py 获取。',
    ))
    ld.add_action(DeclareLaunchArgument(
        'camera2_serial',
        default_value='',
        description='Serial number of camera2 (吸盘杆相机). 运行 list_camera_serials.py 获取。',
    ))

    # ========== 副进程: 标定节点 ==========
    calibration_node = Node(
        package='rc_camera_driver',
        executable='calibration_node.py',
        name='calibration_node',
        output='screen',
        emulate_tty=True,
    )

    # ========== 主进程: 检测节点 ==========
    detection_node = Node(
        package='rc_camera_driver',
        executable='detection_node.py',
        name='detection_node',
        output='screen',
        emulate_tty=True,
        condition=IfCondition(enable_detection_node),
        parameters=[{
            'camera1_serial': camera1_serial,
            'camera2_serial': camera2_serial,
        }],
    )

    # ========== 可选: 雷达九宫格角点 + 彩色图KFS占用检测 ==========
    grid_kfs_node = Node(
        package='rc_camera_driver',
        executable='grid_kfs_node.py',
        name='grid_kfs_node',
        output='screen',
        emulate_tty=True,
        parameters=[grid_kfs_params],
        condition=IfCondition(enable_grid_kfs),
    )

    ld.add_action(calibration_node)
    ld.add_action(detection_node)
    ld.add_action(grid_kfs_node)

    return ld
