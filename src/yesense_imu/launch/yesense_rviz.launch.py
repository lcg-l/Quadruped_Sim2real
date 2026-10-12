from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('yesense_port', default_value='/dev/ttyS7'),
        DeclareLaunchArgument('yesense_baudrate', default_value='460800'),
        Node(package='yesense_imu', executable='yesense_imu_node', output='screen',
             parameters=[{'yesense_port': LaunchConfiguration('yesense_port'),
                          'yesense_baudrate': ParameterValue(LaunchConfiguration('yesense_baudrate'), value_type=int)}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d',
             PathJoinSubstitution([FindPackageShare('yesense_imu'), 'rviz', 'yesense.rviz'])]),
    ])
