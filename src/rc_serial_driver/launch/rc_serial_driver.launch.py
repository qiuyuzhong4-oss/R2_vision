from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description() -> LaunchDescription:
    config = os.path.join(get_package_share_directory('rc_serial_driver'), 'config', 'serial_driver.yaml')
    return LaunchDescription([
        Node(
            package='rc_serial_driver',
            executable='rc_serial_driver',
            output='screen',
            parameters=[config],
        )
    ])
