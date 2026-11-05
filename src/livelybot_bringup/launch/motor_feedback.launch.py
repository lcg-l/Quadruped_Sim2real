from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Launch the motor feedback utility with a generated parameter file."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            description='ROS 2 YAML with robot.* node parameters',
        ),
        Node(
            package='livelybot_bringup',
            executable='motor_feedback',
            name='motor_feedback',
            output='screen',
            parameters=[LaunchConfiguration('params_file')],
        ),
    ])
