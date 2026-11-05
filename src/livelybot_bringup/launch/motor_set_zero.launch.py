from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Launch the motor zero-setting utility with a generated parameter file."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            description='ROS 2 YAML with robot.* node parameters',
        ),
        DeclareLaunchArgument('motor_index', default_value='-1'),
        Node(
            package='livelybot_bringup',
            executable='motor_set_zero',
            name='motor_set_zero',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'motor_index': ParameterValue(
                        LaunchConfiguration('motor_index'),
                        value_type=int,
                    ),
                },
            ],
        ),
    ])
