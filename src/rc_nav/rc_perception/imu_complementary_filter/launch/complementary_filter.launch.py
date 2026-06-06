from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package='imu_complementary_filter',
                executable='complementary_filter_node',
                name='complementary_filter_gain_node',
                output='screen',
                parameters=[
                    {'do_bias_estimation': True},
                    {'do_adaptive_gain': True},
                    {'use_mag': False},
                    {'gain_acc': 0.01},
                    {'gain_mag': 0.01},
                    # Livox MID360 的 IMU 加速度约为 1g；滤波器内部按 9.81m/s^2 判断静止。
                    {'linear_acceleration_scale': 9.81},
                    # 打开 IMU 调试话题，发布雷达 IMU 的 roll/pitch/yaw 欧拉角。
                    {'publish_debug_topics': True},
                ],
                remappings=[
                	('/imu/data_raw', '/livox/imu'),
                ]
            )
        ]
    )
