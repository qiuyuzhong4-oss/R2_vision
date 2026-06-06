#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('rc_camera_driver')
    params_file = os.path.join(pkg_share, 'config', 'camera_driver.yaml')

    enable_camera1 = LaunchConfiguration('enable_camera1')
    enable_camera2 = LaunchConfiguration('enable_camera2')
    camera1_serial = ParameterValue(LaunchConfiguration('camera1_serial'), value_type=str)
    camera2_serial = ParameterValue(LaunchConfiguration('camera2_serial'), value_type=str)
    width = LaunchConfiguration('width')
    height = LaunchConfiguration('height')
    fps = LaunchConfiguration('fps')
    camera_wait_ms = LaunchConfiguration('camera_wait_ms')
    poll_attempts = LaunchConfiguration('poll_attempts')
    inference_hz = LaunchConfiguration('inference_hz')
    detection_hz = LaunchConfiguration('detection_hz')
    round_robin_cameras = LaunchConfiguration('round_robin_cameras')
    show_debug = LaunchConfiguration('show_debug')
    enable_kfs_model = LaunchConfiguration('enable_kfs_model')
    enable_gan_model = LaunchConfiguration('enable_gan_model')
    enable_weapon_model = LaunchConfiguration('enable_weapon_model')
    kfs_model_path = LaunchConfiguration('kfs_model_path')
    gan_model_path = LaunchConfiguration('gan_model_path')
    weapon_model_path = LaunchConfiguration('weapon_model_path')
    model_imgsz = LaunchConfiguration('model_imgsz')

    return LaunchDescription([
        DeclareLaunchArgument('enable_camera1', default_value='true'),
        DeclareLaunchArgument('enable_camera2', default_value='false'),
        DeclareLaunchArgument('camera1_serial', default_value=''),
        DeclareLaunchArgument('camera2_serial', default_value=''),
        DeclareLaunchArgument('width', default_value='640'),
        DeclareLaunchArgument('height', default_value='480'),
        DeclareLaunchArgument('fps', default_value='15'),
        DeclareLaunchArgument('camera_wait_ms', default_value='80'),
        DeclareLaunchArgument('poll_attempts', default_value='4'),
        DeclareLaunchArgument('inference_hz', default_value='4.0'),
        DeclareLaunchArgument('detection_hz', default_value='4.0'),
        DeclareLaunchArgument('round_robin_cameras', default_value='true'),
        DeclareLaunchArgument('show_debug', default_value='false'),
        DeclareLaunchArgument('enable_kfs_model', default_value='true'),
        DeclareLaunchArgument('enable_gan_model', default_value='false'),
        DeclareLaunchArgument('enable_weapon_model', default_value='true'),
        DeclareLaunchArgument('kfs_model_path', default_value=''),
        DeclareLaunchArgument('gan_model_path', default_value=''),
        DeclareLaunchArgument('weapon_model_path', default_value=''),
        DeclareLaunchArgument('model_imgsz', default_value='320'),
        Node(
            package='rc_camera_driver',
            executable='camera_detection_node.py',
            name='camera_detection_node',
            output='screen',
            emulate_tty=True,
            parameters=[
                params_file,
                {
                    'enable_camera1': enable_camera1,
                    'enable_camera2': enable_camera2,
                    'camera1_serial': camera1_serial,
                    'camera2_serial': camera2_serial,
                    'width': width,
                    'height': height,
                    'fps': fps,
                    'camera_wait_ms': camera_wait_ms,
                    'poll_attempts': poll_attempts,
                    'inference_hz': inference_hz,
                    'detection_hz': detection_hz,
                    'round_robin_cameras': round_robin_cameras,
                    'show_debug': show_debug,
                    'enable_kfs_model': enable_kfs_model,
                    'enable_gan_model': enable_gan_model,
                    'enable_weapon_model': enable_weapon_model,
                    'kfs_model_path': kfs_model_path,
                    'gan_model_path': gan_model_path,
                    'weapon_model_path': weapon_model_path,
                    'model_imgsz': model_imgsz,
                },
            ],
        ),
    ])
