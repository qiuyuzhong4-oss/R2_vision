from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    mission_config = os.path.join(
        get_package_share_directory('rc_decision'),
        'config',
        'mission.yaml'
    )

    enable_mission_manager = LaunchConfiguration('enable_mission_manager')
    enable_route_executor = LaunchConfiguration('enable_route_executor')
    enable_weapon_head = LaunchConfiguration('enable_weapon_head')
    enable_merlin_adapter = LaunchConfiguration('enable_merlin_adapter')
    enable_kfs_planner = LaunchConfiguration('enable_kfs_planner')
    enable_step_node = LaunchConfiguration('enable_step_node')

    return LaunchDescription([
        DeclareLaunchArgument(
            'enable_mission_manager',
            default_value='true',
            description='Start top-level R2 mission manager node'),
        DeclareLaunchArgument(
            'enable_route_executor',
            default_value='true',
            description='Start route executor node'),
        DeclareLaunchArgument(
            'enable_weapon_head',
            default_value='true',
            description='Start weapon head action and docking node'),
        DeclareLaunchArgument(
            'enable_merlin_adapter',
            default_value='true',
            description='Start Merlin/KFS planner adapter node'),
        DeclareLaunchArgument(
            'enable_kfs_planner',
            default_value='true',
            description='Start KFS path planner node'),
        DeclareLaunchArgument(
            'enable_step_node',
            default_value='true',
            description='Start KFS stair-step command node'),
        Node(
            package='rc_decision',
            executable='mission_manager_node',
            name='mission_manager',
            output='screen',
            parameters=[{'mission_config_path': mission_config}],
            condition=IfCondition(enable_mission_manager),
        ),
        Node(
            package='rc_decision',
            executable='route_executor_node',
            name='route_executor',
            output='screen',
            parameters=[{'mission_config_path': mission_config}],
            condition=IfCondition(enable_route_executor),
        ),
        Node(
            package='rc_decision',
            executable='weapon_head_node',
            name='weapon_head',
            output='screen',
            parameters=[{'mission_config_path': mission_config}],
            condition=IfCondition(enable_weapon_head),
        ),
        Node(
            package='rc_decision',
            executable='merlin_route_adapter_node',
            name='merlin_route_adapter',
            output='screen',
            parameters=[{'mission_config_path': mission_config}],
            condition=IfCondition(enable_merlin_adapter),
        ),
        Node(
            package='rc_decision',
            executable='kfs_planner_node',
            name='kfs_planner',
            output='screen',
            parameters=[mission_config],
            condition=IfCondition(enable_kfs_planner),
        ),
        Node(
            package='rc_decision',
            executable='step_node',
            name='step_node',
            output='screen',
            parameters=[mission_config],
            condition=IfCondition(enable_step_node),
        ),
    ])
