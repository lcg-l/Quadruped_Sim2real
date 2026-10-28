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
    root = LaunchConfiguration('policy_root')
    name = LaunchConfiguration('policy_name')
    defaults = {
        'policy_root': PathJoinSubstitution([FindPackageShare('quadruped_deploy'), 'policy']),
        'policy_name': 'himloco',
        'devices_config_path': PathJoinSubstitution([root, 'devices.yaml']),
        'imu_zero_config_path': PathJoinSubstitution([root, 'imu_zero.yaml']),
        'flip_policy_model_path': PathJoinSubstitution([root, 'flip', 'flip.rknn']),
        'flip_reference_path': PathJoinSubstitution([root, 'flip', 'backflip_reference.csv']),
        'flip_policy_config_path': PathJoinSubstitution([root, 'flip', 'config.yaml']),
        'flip_policy_metadata_path': PathJoinSubstitution([root, 'flip', 'metadata.yaml']),
    }
    if mode in ('deploy', 'feedback', 'set_zero'):
        defaults['hardware_config_path'] = PathJoinSubstitution([root, 'ri_4438_hardware.yaml'])
    if mode in ('deploy', 'joy'):
        defaults['joy_config_path'] = PathJoinSubstitution([root, 'joy.yaml'])
    if mode == 'deploy':
        defaults.update({
            'safety_config_path': PathJoinSubstitution([root, 'safety.yaml']),
            'policy_config_path': PathJoinSubstitution([root, name, 'config.yaml']),
            'policy_model_path': PathJoinSubstitution([root, name, 'policy.rknn']),
            'policy_metadata_path': PathJoinSubstitution([root, name, 'metadata.yaml']),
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
        devices = load_parameters(values['devices_config_path'])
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
            registry = read_yaml(Path(values['policy_root']) / 'registry.yaml')
            if values['policy_name'] not in registry.get('policies', {}):
                raise ValueError('policy_name is not registered: ' + values['policy_name'])
            node('yesense_imu', 'yesense_imu_node', devices, name='yesense_imu_node',
                 remappings=[('imu/data', '/imu/data_uncalibrated')],
                 respawn=True, respawn_delay=3.0)
            node('quadruped_deploy', 'imu_calibration_node', {
                'imu_zero_config_path': values['imu_zero_config_path'],
                'calibrate_only': False,
            }, name='imu_calibration_node', required=True)
            params = {**devices, **load_parameters(values['hardware_config_path'],
                      values['joy_config_path'], values['safety_config_path'])}
            metadata = read_yaml(values['policy_metadata_path'])
            verified = metadata.get('board_runtime_verified', False)
            if type(verified) is not bool:
                raise ValueError('board_runtime_verified must be a boolean')
            params['policy_metadata.board_runtime_verified'] = verified
            for key in ('policy_name', 'policy_config_path', 'policy_model_path', 'policy_metadata_path',
                        'flip_policy_model_path', 'flip_reference_path'):
                params[key] = values[key]
            params['flip_policy_config_path'] = values['flip_policy_config_path']
            params['flip_policy_metadata_path'] = values['flip_policy_metadata_path']
            params.update({
                'imu_zero_config_path': values['imu_zero_config_path'],
                'imu_startup_gate_enabled': True,
                'front_flip_enabled': boolean(values['front_flip_enabled']),
                'flip_trajectory_dir': str(Path(values['policy_root']) / 'stage_wise_flips'),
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
