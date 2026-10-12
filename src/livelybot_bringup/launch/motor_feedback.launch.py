from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # Use a standard ROS 2 parameter file for standalone SDK diagnostics.
    return LaunchDescription([
        DeclareLaunchArgument('params_file', description='ROS 2 YAML with robot.* node parameters'),
        Node(package='livelybot_bringup', executable='motor_feedback',
             name='motor_feedback', output='screen',
             parameters=[LaunchConfiguration('params_file')]),
    ])
