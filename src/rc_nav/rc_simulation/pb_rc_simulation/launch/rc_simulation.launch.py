#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory, get_package_share_path

from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration, Command
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.conditions import LaunchConfigurationEquals
from launch.conditions import IfCondition
from launch.actions.append_environment_variable import AppendEnvironmentVariable
from launch.actions import SetEnvironmentVariable

# Enum for world types
class WorldType:
    RC_2026 = 'RC_2026'

def get_world_config(world_type):
    world_configs = {
        WorldType.RC_2026: {
            'x': '0.5',
            'y': '6.94',
            'z': '0.06',
            'yaw': '-1.57',
            'world_path': 'RC_2026/RC_2026.world'
        }
    }
    return world_configs.get(world_type, None)

def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory('pb_rc_simulation')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    default_world_config = get_world_config(WorldType.RC_2026)

    # Specify xacro path
    default_robot_description = Command(['xacro ', os.path.join(
    get_package_share_directory('pb_rc_simulation'), 'urdf', 'simulation_waking_robot.xacro')])

    # Create the launch configuration variables
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('rviz', default='false')
    use_gazebo_gui = LaunchConfiguration('gazebo_gui')
    robot_description = LaunchConfiguration('robot_description')
    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')
    spawn_z = LaunchConfiguration('spawn_z')
    spawn_yaw = LaunchConfiguration('spawn_yaw')

    # Set Gazebo plugin path
    append_enviroment = AppendEnvironmentVariable(
        'GAZEBO_PLUGIN_PATH',
        os.path.join(os.path.join(get_package_share_directory('pb_rc_simulation'), 'meshes', 'obstacles', 'obstacle_plugin', 'lib'))
    )

    # Set Gazebo model path so that model://RC_2026/... URIs can be resolved
    append_model_path = AppendEnvironmentVariable(
        'GAZEBO_MODEL_PATH',
        os.path.join(get_package_share_directory('pb_rc_simulation'), 'meshes')
    )

    # Disable online model database lookup to prevent gzclient from hanging
    disable_model_db = SetEnvironmentVariable(
        'GAZEBO_MODEL_DATABASE_URI',
        ''
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='True',
        description='Use simulation (Gazebo) clock if true'
    )

    declare_world_cmd = DeclareLaunchArgument(
        'world',
        default_value=WorldType.RC_2026,
        description='Choose the Gazebo world name'
    )

    declare_rviz_config_file_cmd = DeclareLaunchArgument(
        'rviz_config_file',
        default_value=os.path.join(bringup_dir, 'rviz', 'rviz2.rviz'),
        description='Full path to the RVIZ config file to use'
    )

    declare_gazebo_gui_cmd = DeclareLaunchArgument(
        'gazebo_gui',
        default_value='True',
        description='Start Gazebo client GUI if true'
    )

    declare_robot_description_cmd = DeclareLaunchArgument(
        'robot_description',
        default_value=default_robot_description,
        description='Robot description'
    )

    declare_spawn_x_cmd = DeclareLaunchArgument(
        'spawn_x',
        default_value=default_world_config['x'],
        description='Robot spawn x in Gazebo world frame'
    )

    declare_spawn_y_cmd = DeclareLaunchArgument(
        'spawn_y',
        default_value=default_world_config['y'],
        description='Robot spawn y in Gazebo world frame'
    )

    declare_spawn_z_cmd = DeclareLaunchArgument(
        'spawn_z',
        default_value=default_world_config['z'],
        description='Robot spawn z in Gazebo world frame'
    )

    declare_spawn_yaw_cmd = DeclareLaunchArgument(
        'spawn_yaw',
        default_value=default_world_config['yaw'],
        description='Robot spawn yaw in Gazebo world frame (radians)'
    )

    # Specify the actions
    gazebo_client_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py')),
        condition=IfCondition(use_gazebo_gui),
        launch_arguments={'gui_required': 'true'}.items(),
    )

    start_joint_state_publisher_cmd = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': robot_description
        }],
        output='screen'
    )

    start_robot_state_publisher_cmd = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': robot_description
        }],
        output='screen'
    )

    start_rviz_cmd = Node(
        condition=IfCondition(use_rviz),
        package='rviz2',
        namespace='',
        executable='rviz2',
        arguments=['-d' + os.path.join(bringup_dir, 'rviz', 'rviz2.rviz')]
    )

    def create_gazebo_launch_group(world_type):
        world_config = get_world_config(world_type)
        if world_config is None:
            return None

        return GroupAction(
            condition=LaunchConfigurationEquals('world', world_type),
            actions=[
                Node(
                    package='gazebo_ros',
                    executable='spawn_entity.py',
                    arguments=[
                        '-entity', 'R2',
                        '-topic', 'robot_description',
                        '-x', spawn_x,
                        '-y', spawn_y,
                        '-z', spawn_z,
                        '-Y', spawn_yaw
                    ],
                ),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')),
                    launch_arguments={
                        'world': os.path.join(bringup_dir, 'world', world_config['world_path']),
                        'server_required': 'true',
                    }.items(),
                )
            ]
        )

    bringup_RC_2026_cmd_group = create_gazebo_launch_group(WorldType.RC_2026)

    # Create the launch description and populate
    ld = LaunchDescription()

    # Set environment variables
    ld.add_action(append_enviroment)
    ld.add_action(append_model_path)
    ld.add_action(disable_model_db)

    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_world_cmd)
    ld.add_action(declare_rviz_config_file_cmd)
    ld.add_action(declare_gazebo_gui_cmd)
    ld.add_action(declare_robot_description_cmd)
    ld.add_action(declare_spawn_x_cmd)
    ld.add_action(declare_spawn_y_cmd)
    ld.add_action(declare_spawn_z_cmd)
    ld.add_action(declare_spawn_yaw_cmd)
    ld.add_action(gazebo_client_launch)
    ld.add_action(start_joint_state_publisher_cmd)
    ld.add_action(start_robot_state_publisher_cmd)
    ld.add_action(bringup_RC_2026_cmd_group) # type: ignore

    # Uncomment this line if you want to start RViz
    ld.add_action(start_rviz_cmd)

    return ld
