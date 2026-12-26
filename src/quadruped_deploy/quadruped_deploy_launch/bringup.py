"""ROS 2 launch descriptions shared by deployment and hardware diagnostics."""
import os
from pathlib import Path
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from quadruped_config import (boolean, detect_target_platform,
                              load_device_parameters, load_parameters,
                              read_yaml, resolve_robot_paths)


def detect_policy_backend(device_tree_root='/proc/device-tree'):
    """Detect the policy backend from Linux device-tree identity.

    Args:
        device_tree_root: Directory containing the model and compatible files.

    Returns:
        ``npu`` for RK3588 or ``cpu`` for NVIDIA Orin.

    Raises:
        ValueError: The target is neither a recognized RK3588 nor Orin device.
    """
    try:
        platform = detect_target_platform(device_tree_root)
    except ValueError as error:
        raise ValueError(
            'unable to identify RK3588 or NVIDIA Orin; '
            'set policy_backend:=cpu or npu') from error
    return 'npu' if platform == 'rk3588' else 'cpu'


def detect_vision_policy_backend(device_tree_root='/proc/device-tree'):
    """Detect the visual policy accelerator from Linux device-tree identity.

    Args:
        device_tree_root: Directory containing the model and compatible files.

    Returns:
        ``npu`` for RK3588 or ``gpu`` for NVIDIA Orin.

    Raises:
        ValueError: The target is neither a recognized RK3588 nor Orin device.
    """
    platform_backend = detect_policy_backend(device_tree_root)
    return 'npu' if platform_backend == 'npu' else 'gpu'


def d435i_connected(sysfs_root='/sys/bus/usb/devices'):
    """Check whether Linux USB sysfs identifies an Intel RealSense D435i.

    Args:
        sysfs_root: USB device directory exposed by sysfs.

    Returns:
        True when a D435i is present, otherwise False.
    """
    root = Path(sysfs_root)
    if not root.is_dir():
        return False
    for product_path in root.glob('*/product'):
        try:
            product = product_path.read_text(encoding='utf-8', errors='ignore').strip().lower()
            vendor_path = product_path.parent / 'idVendor'
            vendor = vendor_path.read_text(encoding='ascii').strip().lower()
        except OSError:
            continue
        if vendor == '8086' and '435i' in product:
            return True
    return False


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
        'platform': os.environ.get('SIM2REAL_PLATFORM', 'auto'),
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
            'policy_backend': os.environ.get('SIM2REAL_POLICY_BACKEND', 'auto'),
            'vision_policy_backend': os.environ.get(
                'SIM2REAL_VISION_POLICY_BACKEND', 'auto'),
            'policy_model_path': '',
            'roll_left_policy_model_path': '',
            'roll_right_policy_model_path': '',
            "get_up_policy_model_path": "",
            "inverted_policy_model_path": "",
            'handstand_enabled': 'auto',
            'front_flip_enabled': 'true',
            'obs_logging_enabled': 'true',
            'obs_logging_save_path': os.path.expanduser('~/sim2real_logs'),
            'obs_logging_max_storage_gb': '0.5',
            'vision_policy': 'auto',
            'vision_depth_topic': '/camera/camera/depth/image_rect_raw',
            'vision_depth_timeout_sec': '0.25',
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
            values['platform'] = values['platform'].lower()
            if values['platform'] == 'auto':
                values['platform'] = detect_target_platform()
            if values['platform'] not in ('rk3588', 'orin'):
                raise ValueError(
                    'platform must be auto, rk3588 or orin: ' + values['platform'])
            values['policy_backend'] = values['policy_backend'].lower()
            if values['policy_backend'] == 'auto':
                values['policy_backend'] = detect_policy_backend()
            if values['policy_backend'] not in ('cpu', 'npu'):
                raise ValueError('policy_backend must be auto, cpu or npu: ' + values['policy_backend'])
            model_extension = '.onnx' if values['policy_backend'] == 'cpu' else '.rknn'
            values['vision_policy_backend'] = values['vision_policy_backend'].lower()
            if values['vision_policy_backend'] == 'auto':
                values['vision_policy_backend'] = detect_vision_policy_backend()
            if values['vision_policy_backend'] not in ('gpu', 'npu'):
                raise ValueError(
                    'vision_policy_backend must be auto, gpu or npu: ' +
                    values['vision_policy_backend'])
            vision_model_extension = (
                '.onnx' if values['vision_policy_backend'] == 'gpu' else '.rknn')
            vision_mode = values['vision_policy'].lower()
            if vision_mode not in ('auto', 'on', 'off'):
                raise ValueError('vision_policy must be auto, on or off: ' + values['vision_policy'])
            values['vision_policy_enabled'] = (
                d435i_connected() if vision_mode == 'auto' else vision_mode == 'on'
            )
            values['policy_config_path'] = str(robot_paths.root / 'policy' / 'locomotion' / 'trot' / 'config.yaml')
            if values['roll_policy_config_path'] == '':
                values['roll_policy_config_path'] = str(robot_paths.roll_policy)
            values['get_up_policy_config_path'] = str(robot_paths.root / 'policy' / 'get_up' / 'config.yaml')
            values['inverted_policy_config_path'] = str(robot_paths.root / 'policy' / 'locomotion' / 'inverted' / 'config.yaml')
            values['flip_policy_dir'] = str(robot_paths.flip_policy.parent)
            values['flip_policy_config_path'] = str(robot_paths.flip_policy)
            values['policy_model_path'] = values['policy_model_path'] or str(
                robot_paths.root / 'policy' / 'locomotion' / 'trot' / ('policy' + model_extension))
            if values['roll_left_policy_model_path'] == '':
                values['roll_left_policy_model_path'] = str(
                    robot_paths.root / 'policy' / 'rolls' / ('left' + model_extension))
            if values['roll_right_policy_model_path'] == '':
                values['roll_right_policy_model_path'] = str(
                    robot_paths.root / 'policy' / 'rolls' / ('right' + model_extension))
            values['get_up_policy_model_path'] = str(
                robot_paths.root / 'policy' / 'get_up' / ('policy' + model_extension))
            values['inverted_policy_model_path'] = str(
                robot_paths.root / 'policy' / 'locomotion' / 'inverted' / ('policy' + model_extension))
            values['flip_policy_model_path'] = str(
                robot_paths.root / 'policy' / 'flips' / ('backflip' + model_extension))
            values['flip_reference_path'] = (
                '' if values['policy_backend'] == 'cpu' else
                str(robot_paths.root / 'policy' / 'flips' / 'backflip_reference.csv'))
            vision_dir = robot_paths.root / 'policy' / 'locomotion' / 'vision'
            values['vision_policy_model_path'] = str(
                vision_dir / ('policy' + vision_model_extension))
            values['vision_policy_metadata_path'] = str(vision_dir / 'policy.json')
        values['config_root'] = str(Path(values['config_root']))
        values['robot_root'] = str(Path(values['robot_root']))
        if mode == 'deploy':
            values['policy_backend'] = values['policy_backend'].lower()
        devices = load_device_parameters(
            values['devices_config_path'],
            values['platform'] if mode == 'deploy' else None)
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

        if mode in ('deploy', 'joy'):
            joy = load_parameters(values['joy_config_path'])
            node('quadruped_deploy', 'joystick_adapter.py', {**joy, **devices}, name='joy_teleop')
        if mode == 'deploy':
            if values['vision_policy_enabled']:
                if not Path(values['vision_policy_model_path']).is_file() or not Path(values['vision_policy_metadata_path']).is_file():
                    raise ValueError(
                        'D435i detected but visual policy artifacts are missing: ' +
                        str(Path(values['vision_policy_model_path']).parent)
                    )
                try:
                    realsense_share = get_package_share_directory('realsense2_camera')
                except PackageNotFoundError as exception:
                    raise ValueError(
                        'D435i detected but ROS 2 package realsense2_camera is not installed'
                    ) from exception
                actions.append(LogInfo(msg=(
                    'D435i detected: using the ' +
                    ('ONNX CUDA GPU' if values['vision_policy_backend'] == 'gpu'
                     else 'RKNN NPU') +
                    ' visual locomotion policy')))
                actions.append(IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        str(Path(realsense_share) / 'launch' / 'rs_launch.py')),
                    launch_arguments={
                        'camera_name': 'camera',
                        'camera_namespace': 'camera',
                        'enable_depth': 'true',
                        'enable_color': 'false',
                        'enable_infra1': 'false',
                        'enable_infra2': 'false',
                        'enable_gyro': 'false',
                        'enable_accel': 'false',
                        'depth_module.depth_profile': '424x240x30',
                        'align_depth.enable': 'false',
                        'pointcloud.enable': 'false',
                    }.items()))
            else:
                actions.append(LogInfo(msg='D435i not detected: using the existing blind locomotion policy'))
            node('yesense_imu', 'yesense_imu_node', devices, name='yesense_imu_node',
                 respawn=True, respawn_delay=3.0)
            params = {**devices, **load_parameters(values['common_hardware_config_path'],
                      values['hardware_config_path'],
                      values['software_config_path'],
                      values['joy_config_path'])}
            for key in ('policy_name', 'roll_policy_name', 'get_up_policy_name', 'inverted_policy_name', 'policy_backend', 'vision_policy_backend', 'policy_config_path',
                        'roll_policy_config_path', 'get_up_policy_config_path', 'inverted_policy_config_path', 'policy_model_path',
                        'roll_left_policy_model_path', 'roll_right_policy_model_path', 'get_up_policy_model_path', 'inverted_policy_model_path', 'flip_policy_dir', 'flip_policy_model_path', 'flip_reference_path'):
                params[key] = values[key]
            params['inverted_enabled'] = True
            params['flip_policy_config_path'] = values['flip_policy_config_path']
            params.update({
                'vision_policy.enabled': values['vision_policy_enabled'],
                'vision_policy.model_path': values['vision_policy_model_path'],
                'vision_policy.metadata_path': values['vision_policy_metadata_path'],
                'vision_policy.source_robot': 'ri_4438',
                'vision_policy.depth_topic': values['vision_depth_topic'],
                'vision_policy.depth_timeout_sec': float(values['vision_depth_timeout_sec']),
                'front_flip_enabled': boolean(values['front_flip_enabled']),
                'obs_logging.enabled': boolean(values['obs_logging_enabled']),
                'obs_logging.save_path': values['obs_logging_save_path'],
                'obs_logging.max_storage_gb': float(values['obs_logging_max_storage_gb']),
            })
            if values['handstand_enabled'] == 'auto':
                params['handstand_enabled'] = True
            else:
                params['handstand_enabled'] = boolean(values['handstand_enabled'])
            if params['handstand_enabled']:
                handstand_dir = robot_paths.root / 'policy' / 'locomotion' / 'handstand'
                handstand_config = handstand_dir / 'config.yaml'
                handstand_model = handstand_dir / ('policy' + model_extension)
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
