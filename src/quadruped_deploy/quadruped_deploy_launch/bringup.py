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
from quadruped_config import boolean, load_parameters, read_yaml, resolve_robot_paths


def make_launch(mode):
    config_root = LaunchConfiguration('config_root')
    robot_root = LaunchConfiguration('robot_root')
    robot_name = LaunchConfiguration('robot_name')
    defaults = {
        'config_root': PathJoinSubstitution([FindPackageShare('quadruped_deploy'), 'config']),
        'robot_root': PathJoinSubstitution([FindPackageShare('quadruped_deploy'), 'robot', 'ri_4530']),
        'policy_name': 'trot_supermimic',
        'roll_policy_name': 'ri4438_ground_roll_supermimic',
        'get_up_policy_name': 'get_up_supermimic',
        'inverted_policy_name': 'inverted_supermimic',
        # The embedded SDK cannot report the motor model yet, so selection is
        # explicit. Keep the newer robot as the safe default.
        'robot_name': 'ri_4530',
        'devices_config_path': PathJoinSubstitution([config_root, 'devices.yaml']),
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
            'roll_policy_config_path': '',
            'get_up_policy_config_path': '',
            'inverted_policy_config_path': '',
            'policy_backend': 'npu',
            'policy_model_path': '',
            'roll_left_policy_model_path': '',
            'roll_right_policy_model_path': '',
            "get_up_policy_model_path": "",
            "inverted_policy_model_path": "",
            'handstand_enabled': 'auto',
            'front_flip_enabled': 'true',
            'onnx_flips_enabled': 'true',
            'obs_logging_enabled': 'true',
            'obs_logging_save_path': os.path.expanduser('~/sim2real_logs'),
            'obs_logging_max_storage_gb': '0.5',
            'control_input': 'physical',
        })
    elif mode == 'feedback':
        defaults.update(print_rate_hz='2.0', query_rate_hz='50.0', startup_timeout_s='3.0', once='false')
    elif mode == 'set_zero':
        defaults['motor_index'] = '-1'

    def setup(context):
        values = {key: LaunchConfiguration(key).perform(context) for key in defaults}
        if mode in ('deploy', 'feedback', 'set_zero'):
            robot_paths = resolve_robot_paths(values['robot_root'], values['robot_name'])
            values['robot_root'] = str(robot_paths.root)
            values['hardware_config_path'] = str(robot_paths.hardware)
        if mode == 'deploy':
            values['software_config_path'] = str(robot_paths.software)
            values['policy_config_path'] = str(robot_paths.root / 'policy' / 'locomotion' / 'trot' / 'config.yaml')
            if values['roll_policy_config_path'] == '':
                values['roll_policy_config_path'] = str(robot_paths.roll_policy)
            values['get_up_policy_config_path'] = str(robot_paths.root / 'policy' / 'get_up' / 'config.yaml')
            values['inverted_policy_config_path'] = str(robot_paths.root / 'policy' / 'locomotion' / 'inverted' / 'config.yaml')
            values['flip_policy_dir'] = str(robot_paths.flip_policy.parent)
            values['flip_policy_config_path'] = str(robot_paths.flip_policy)
            values['policy_model_path'] = values['policy_model_path'] or str(
                robot_paths.root / 'policy' / 'locomotion' / 'trot' /
                ('policy.onnx' if values['policy_backend'].lower() == 'cpu' else 'policy.rknn'))
            if values['roll_left_policy_model_path'] == '':
                values['roll_left_policy_model_path'] = str(
                    robot_paths.root / 'policy' / 'rolls' / 'left.onnx')
            if values['roll_right_policy_model_path'] == '':
                values['roll_right_policy_model_path'] = str(
                    robot_paths.root / 'policy' / 'rolls' / 'right.onnx')
            values['get_up_policy_model_path'] = str(robot_paths.root / 'policy' / 'get_up' / ('policy.onnx' if values['policy_backend'].lower() == 'cpu' else 'policy.rknn'))
            values['inverted_policy_model_path'] = str(robot_paths.root / 'policy' / 'locomotion' / 'inverted' / 'policy.onnx')
            values['flip_policy_model_path'] = str(robot_paths.root / 'policy' / 'flips' / 'backflip.onnx')
            values['flip_reference_path'] = ''
        values['config_root'] = str(Path(values['config_root']))
        values['robot_root'] = str(Path(values['robot_root']))
        if mode == 'deploy':
            values['policy_backend'] = values['policy_backend'].lower()
            if values['policy_backend'] not in ('cpu', 'npu'):
                raise ValueError('policy_backend must be cpu or npu: ' + values['policy_backend'])
            values['control_input'] = values['control_input'].lower()
            if values['control_input'] not in ('physical', 'ble'):
                raise ValueError('control_input must be physical or ble: ' + values['control_input'])
        devices = load_parameters(values['devices_config_path'])
        if mode == 'deploy':
            profile = read_yaml(values['policy_config_path'])
            if profile.get('policy_name') != values['policy_name']:
                raise ValueError(
                    f"policy_name {values['policy_name']!r} does not match robot profile "
                    f"{profile.get('policy_name')!r}"
                )
            roll_profile = read_yaml(values['roll_policy_config_path'])
            if roll_profile['policy_name'] != values['roll_policy_name']:
                raise ValueError(
                    f"roll_policy_name {values['roll_policy_name']!r} does not match robot profile "
                    f"{roll_profile['policy_name']!r}"
                )
            get_up_profile = read_yaml(values['get_up_policy_config_path'])
            if get_up_profile.get('policy_name') != values['get_up_policy_name']:
                raise ValueError(
                    f"get_up_policy_name {values['get_up_policy_name']!r} does not match robot profile "
                    f"{get_up_profile.get('policy_name')!r}"
                )
            inverted_profile = read_yaml(values['inverted_policy_config_path'])
            if inverted_profile['policy_name'] != values['inverted_policy_name']:
                raise ValueError(
                    f"inverted_policy_name {values['inverted_policy_name']!r} does not match robot profile "
                    f"{inverted_profile['policy_name']!r}"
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

        if mode == 'joy' or (mode == 'deploy' and values['control_input'] == 'physical'):
            joy = load_parameters(values['joy_config_path'])
            node('quadruped_deploy', 'joystick_adapter.py', {**joy, **devices}, name='joy_teleop')
        if mode == 'deploy':
            node('yesense_imu', 'yesense_imu_node', devices, name='yesense_imu_node',
                 respawn=True, respawn_delay=3.0)
            params = {**devices, **load_parameters(values['common_hardware_config_path'],
                      values['hardware_config_path'],
                      values['software_config_path'],
                      values['joy_config_path'])}
            for key in ('policy_name', 'roll_policy_name', 'get_up_policy_name', 'inverted_policy_name', 'policy_backend', 'policy_config_path',
                        'roll_policy_config_path', 'get_up_policy_config_path', 'inverted_policy_config_path', 'policy_model_path',
                        'roll_left_policy_model_path', 'roll_right_policy_model_path', 'get_up_policy_model_path', 'inverted_policy_model_path', 'flip_policy_dir', 'flip_policy_model_path', 'flip_reference_path'):
                params[key] = values[key]
            params['inverted_enabled'] = values['policy_backend'] == 'cpu'
            params['flip_policy_config_path'] = values['flip_policy_config_path']
            params.update({
                'front_flip_enabled': boolean(values['front_flip_enabled']),
                'onnx_flips_enabled': boolean(values['onnx_flips_enabled']),
                'obs_logging.enabled': boolean(values['obs_logging_enabled']),
                'obs_logging.save_path': values['obs_logging_save_path'],
                'obs_logging.max_storage_gb': float(values['obs_logging_max_storage_gb']),
            })
            if values['handstand_enabled'] == 'auto':
                params['handstand_enabled'] = values['policy_backend'] == 'cpu'
            else:
                params['handstand_enabled'] = boolean(values['handstand_enabled'])
            if params['handstand_enabled']:
                handstand_dir = robot_paths.root / 'policy' / 'locomotion' / 'handstand'
                handstand_config = handstand_dir / 'config.yaml'
                handstand_model = handstand_dir / 'policy.onnx'
                if values['policy_backend'] != 'cpu':
                    raise ValueError('handstand requires policy_backend:=cpu')
                if not handstand_config.is_file() or not handstand_model.is_file():
                    raise ValueError(f'handstand is not installed for {robot_paths.name}: {handstand_dir}')
                params['handstand_policy_config_path'] = str(handstand_config)
                params['handstand_policy_model_path'] = str(handstand_model)
            node('quadruped_deploy', 'quadruped_deploy_node', params,
                 name='quadruped_deploy_node', required=True)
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
