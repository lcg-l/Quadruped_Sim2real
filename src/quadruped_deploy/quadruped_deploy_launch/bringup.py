"""ROS 2 launch descriptions shared by deployment and hardware diagnostics."""
import os
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from .config import boolean, load_parameters, read_yaml


def make_launch(mode):
    config_root = LaunchConfiguration('config_root')
    robot_root = LaunchConfiguration('robot_root')
    robot_name = LaunchConfiguration('robot_name')
    defaults = {
        'config_root': PathJoinSubstitution([FindPackageShare('quadruped_deploy'), 'config']),
        'robot_root': PathJoinSubstitution([FindPackageShare('quadruped_deploy'), 'robot', 'ri_4530']),
        'policy_name': 'himloco',
        # The embedded SDK cannot report the motor model yet, so selection is
        # explicit. Keep the newer robot as the safe default.
        'robot_name': 'ri_4530',
        'devices_config_path': PathJoinSubstitution([config_root, 'devices.yaml']),
        'imu_zero_config_path': PathJoinSubstitution([config_root, 'imu_zero.yaml']),
        'common_hardware_config_path': PathJoinSubstitution([config_root, 'hardware.yaml']),
    }
    if mode in ('deploy', 'feedback', 'set_zero'):
        defaults['hardware_config_path'] = PathJoinSubstitution([robot_root, 'hardware', 'config.yaml'])
    if mode == 'deploy':
        defaults['software_config_path'] = PathJoinSubstitution([robot_root, 'software', 'config.yaml'])
    if mode in ('deploy', 'joy'):
        defaults['joy_config_path'] = PathJoinSubstitution([config_root, 'joy.yaml'])
    if mode == 'deploy':
        defaults.update({
            'policy_config_path': PathJoinSubstitution([robot_root, 'policy', 'locomotion', 'config.yaml']),
            'policy_model_path': PathJoinSubstitution([robot_root, 'policy', 'locomotion', 'policy.rknn']),
            'front_flip_enabled': 'false',
            'obs_logging_enabled': 'true',
            'obs_logging_save_path': os.path.expanduser('~/sim2real_logs'),
            'obs_logging_max_storage_gb': '0.5',
        })
    elif mode == 'feedback':
        defaults.update(print_rate_hz='2.0', query_rate_hz='50.0', startup_timeout_s='3.0', once='false')
    elif mode == 'set_zero':
        defaults['motor_index'] = '-1'

    def setup(context):
        values = {key: LaunchConfiguration(key).perform(context) for key in defaults}
        if values['robot_name'] not in ('ri_4530', 'ri_5036'):
            raise ValueError('robot_name must be ri_4530 or ri_5036: ' + values['robot_name'])
        if mode in ('deploy', 'feedback', 'set_zero'):
            values['robot_root'] = str(Path(values['robot_root']).parent / values['robot_name'])
            values['hardware_config_path'] = str(Path(values['robot_root']) / 'hardware' / 'config.yaml')
        if mode == 'deploy':
            values['software_config_path'] = str(Path(values['robot_root']) / 'software' / 'config.yaml')
        values['config_root'] = str(Path(values['config_root']))
        values['robot_root'] = str(Path(values['robot_root']))
        values['policy_config_path'] = str(Path(values['robot_root']) / 'policy' / 'locomotion' / 'config.yaml')
        values['policy_model_path'] = str(Path(values['robot_root']) / 'policy' / 'locomotion' / 'policy.rknn')
        values['flip_policy_model_path'] = str(Path(values['robot_root']) / 'policy' / 'flips' / 'flip.rknn')
        values['flip_reference_path'] = str(Path(values['robot_root']) / 'policy' / 'flips' / 'backflip_reference.csv')
        values['flip_policy_config_path'] = str(Path(values['robot_root']) / 'policy' / 'flips' / 'config.yaml')
        devices = load_parameters(values['devices_config_path'])
        if mode == 'deploy':
            profile = read_yaml(values['policy_config_path'])
            if profile.get('policy_name') != values['policy_name']:
                raise ValueError(
                    f"policy_name {values['policy_name']!r} does not match robot profile "
                    f"{profile.get('policy_name')!r}"
                )
        actions = []

        def node(package, executable, parameters, required=False, **kwargs):
            # Force string types: paths and profile names can resemble YAML scalars.
            parameters = {k: ParameterValue(v, value_type=str) if isinstance(v, str) else v
                          for k, v in parameters.items()}
            process = Node(package=package, executable=executable, output='screen',
                           parameters=[parameters], **kwargs)
            if required:
                actions.append(RegisterEventHandler(OnProcessExit(
                    target_action=process, on_exit=[EmitEvent(event=Shutdown(
                        reason=f'{executable} exited'))])))
            actions.append(process)

        if mode in ('deploy', 'joy'):
            joy = load_parameters(values['joy_config_path'])
            node('quadruped_deploy', 'joystick_adapter.py', {**joy, **devices}, name='joy_teleop')
        if mode == 'deploy':
            node('yesense_imu', 'yesense_imu_node', devices, name='yesense_imu_node',
                 remappings=[('imu/data', '/imu/data_uncalibrated')],
                 respawn=True, respawn_delay=3.0)
            node('quadruped_deploy', 'imu_calibration_node', {
                'imu_zero_config_path': values['imu_zero_config_path'],
                'calibrate_only': False,
            }, name='imu_calibration_node', required=True)
            params = {**devices, **load_parameters(values['common_hardware_config_path'],
                      values['hardware_config_path'],
                      values['software_config_path'],
                      values['joy_config_path'])}
            for key in ('policy_name', 'policy_config_path', 'policy_model_path',
                        'flip_policy_model_path', 'flip_reference_path'):
                params[key] = values[key]
            params['flip_policy_config_path'] = values['flip_policy_config_path']
            params.update({
                'imu_zero_config_path': values['imu_zero_config_path'],
                'imu_startup_gate_enabled': True,
                'front_flip_enabled': boolean(values['front_flip_enabled']),
                'flip_trajectory_dir': str(Path(values['robot_root']) / 'policy' / 'flips'),
                'obs_logging.enabled': boolean(values['obs_logging_enabled']),
                'obs_logging.save_path': values['obs_logging_save_path'],
                'obs_logging.max_storage_gb': float(values['obs_logging_max_storage_gb']),
            })
            node('quadruped_deploy', 'quadruped_deploy_node', params,
                 name='quadruped_deploy_node', required=True)
        elif mode == 'imu_zero':
            node('yesense_imu', 'yesense_imu_node', devices, name='yesense_imu_node',
                 remappings=[('imu/data', '/imu/data_uncalibrated')],
                 respawn=True, respawn_delay=3.0)
            node('quadruped_deploy', 'imu_calibration_node', {
                'imu_zero_config_path': values['imu_zero_config_path'],
                'calibrate_only': True,
            }, name='imu_calibration_node', required=True)
        elif mode in ('feedback', 'set_zero'):
            params = {**devices, **load_parameters(values['hardware_config_path'])}
            if mode == 'feedback':
                for key in ('print_rate_hz', 'query_rate_hz', 'startup_timeout_s'):
                    params[key] = float(values[key])
                params['once'] = boolean(values['once'])
            else:
                params['motor_index'] = int(values['motor_index'])
            node('livelybot_bringup', 'motor_' + mode, params, name='motor_' + mode, required=True)
        return actions

    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
                             + [OpaqueFunction(function=setup)])
