import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

def generate_launch_description():
    pkg_dir = get_package_share_directory('rc_simpal_move')
    config_file = os.path.join(pkg_dir, 'config', 'simple_move.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time')
    cmd_vel_output_topic = LaunchConfiguration('cmd_vel_output_topic')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock'),
        DeclareLaunchArgument(
            'cmd_vel_output_topic',
            default_value='/cmd_vel_move',
            description='Velocity topic published by global_position_listener'),
        ComposableNodeContainer(
            name='simple_move_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container',
            composable_node_descriptions=[
                ComposableNode(
                    package='rc_simpal_move',
                    plugin='rc_simpal_move::RMSimpleMove',
                    name='global_position_listener',
                    parameters=[
                        config_file,
                        {
                            'use_sim_time': use_sim_time,
                            'cmd_vel_output_topic': cmd_vel_output_topic,
                        },
                    ]
                ),
            ],
            output='screen',
        ),
    ])
