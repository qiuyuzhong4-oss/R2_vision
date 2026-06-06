from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cmd_vel_topic = LaunchConfiguration("cmd_vel_topic")
    vx = LaunchConfiguration("vx")
    vy = LaunchConfiguration("vy")
    wz = LaunchConfiguration("wz")
    publish_rate_hz = LaunchConfiguration("publish_rate_hz")
    duration_s = LaunchConfiguration("duration_s")
    stop_on_exit = LaunchConfiguration("stop_on_exit")

    return LaunchDescription([
        DeclareLaunchArgument(
            "cmd_vel_topic",
            default_value="/cmd_vel_move",
            description="Velocity topic consumed by rc_serial_driver"),
        DeclareLaunchArgument(
            "vx",
            default_value="0.0",
            description="Linear velocity x in m/s"),
        DeclareLaunchArgument(
            "vy",
            default_value="0.0",
            description="Linear velocity y in m/s"),
        DeclareLaunchArgument(
            "wz",
            default_value="0.0",
            description="Angular velocity z in rad/s"),
        DeclareLaunchArgument(
            "publish_rate_hz",
            default_value="20.0",
            description="Twist publish rate"),
        DeclareLaunchArgument(
            "duration_s",
            default_value="0.0",
            description="0 means publish continuously until interrupted"),
        DeclareLaunchArgument(
            "stop_on_exit",
            default_value="true",
            description="Publish zero velocity before exit"),
        Node(
            package="rc_decision",
            executable="cmd_vel_sender_node",
            name="cmd_vel_sender",
            output="screen",
            parameters=[{
                "cmd_vel_topic": ParameterValue(cmd_vel_topic, value_type=str),
                "vx": ParameterValue(vx, value_type=float),
                "vy": ParameterValue(vy, value_type=float),
                "wz": ParameterValue(wz, value_type=float),
                "publish_rate_hz": ParameterValue(publish_rate_hz, value_type=float),
                "duration_s": ParameterValue(duration_s, value_type=float),
                "stop_on_exit": ParameterValue(stop_on_exit, value_type=bool),
            }],
        ),
    ])
