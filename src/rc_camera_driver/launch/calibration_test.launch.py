#!/usr/bin/env python3
"""
calibration_test.launch.py — 相机标定测试启动文件

功能:
  1. 启动导航系统 (雷达+地图+定位) — map→base_link TF
  2. 启动串口驱动 (提供 /data_mcu 给标定节点)
  3. 启动相机驱动 (双 D435)
  4. 启动标定节点 (发布相机 TF)
  5. 启动检测节点 (YOLO 推理, 发布 /detected_objects, 坐标系 map)
  6. 启动可视化工具 (RViz)

前置条件:
  - D435 相机已连接
  - 雷达已连接
  - 下位机 MCU 已上电并连接 /dev/ttyUSB0

用法:
  ros2 launch rc_camera_driver calibration_test.launch.py

启动后等待约 10~15 秒, 让 FAST-LIO 与 ICP 完成初始化,
再观察 RViz 中 camera1/camera2 的 TF 是否稳定, 以及
/detected_objects 是否输出 map 坐标系下的坐标。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.actions import SetRemap


def generate_launch_description():
    ld = LaunchDescription()
    pkg_share = get_package_share_directory('rc_camera_driver')
    nav_share = get_package_share_directory('rc_nav_bringup')
    serial_share = get_package_share_directory('rc_serial_driver')

    # 参数
    rviz_config = os.path.join(nav_share, 'rviz', 'nav2_default_view.rviz')

    # ========== 1. 导航系统 (雷达+地图+定位) ==========
    # 使用 rc_nav_bringup 的 bringup_real.launch.py
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from launch.actions import IncludeLaunchDescription

    nav_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_share, 'launch', 'bringup_real.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'False',
            'autostart': 'True',
            'mode': 'nav',
            'localization': 'gicp',
            'world': 'RC_2026',
        }.items(),
    )

    # ========== 1.5 串口驱动 (提供 /data_mcu 给 calibration_node) ==========
    serial_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(serial_share, 'launch', 'rc_serial_driver.launch.py')
        )
    )

    # ========== 2. 标定节点 (发布相机 TF) ==========
    calibration_node = Node(
        package='rc_camera_driver',
        executable='calibration_node.py',
        name='calibration_node',
        output='screen',
        emulate_tty=True,
    )

    # ========== 3. 检测节点 (发布目标检测结果) ==========
    detection_node = Node(
        package='rc_camera_driver',
        executable='detection_node.py',
        name='detection_node',
        output='screen',
        emulate_tty=True,
    )

    # ========== 4. RViz 可视化 ==========
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
    )

    ld.add_action(nav_bringup)
    ld.add_action(serial_driver)
    ld.add_action(calibration_node)
    ld.add_action(detection_node)
    ld.add_action(rviz_node)

    return ld
