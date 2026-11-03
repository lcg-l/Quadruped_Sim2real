"""Launch external livelybot hardware utilities with project configuration."""

import argparse
import os
from pathlib import Path
import subprocess
import sys
import tempfile

from .config import merged_hardware_parameters, ros_parameter_file


def _defaults() -> tuple[Path, Path, str]:
    package_root = Path(__file__).resolve()
    repo_root_value = os.environ.get('SIM2REAL_REPO_ROOT')
    repo_root = Path(repo_root_value).expanduser() if repo_root_value else None
    if repo_root is None:
        for candidate in package_root.parents:
            if (candidate / 'config' / 'devices.yaml').is_file() and (candidate / 'robot').is_dir():
                repo_root = candidate
                break
    if repo_root is None:
        repo_root = Path.cwd()
    robot_name = os.environ.get('SIM2REAL_ROBOT_NAME', 'ri_4530')
    config_root = Path(os.environ.get('SIM2REAL_CONFIG_ROOT', repo_root / 'config'))
    robot_root = Path(os.environ.get('SIM2REAL_ROBOT_ROOT', repo_root / 'robot' / robot_name))
    return config_root, robot_root, robot_name


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('tool', choices=('set-zero', 'feedback'))
    parser.add_argument('--config-root', type=Path)
    parser.add_argument('--robot-root', type=Path)
    parser.add_argument('--robot-name')
    parser.add_argument('--motor-index', type=int, default=-1)
    parser.add_argument('--once', action='store_true')
    parser.add_argument('--print-rate-hz', type=float)
    parser.add_argument('--query-rate-hz', type=float)
    parser.add_argument('--startup-timeout-s', type=float)
    return parser


def _launch_overrides(values: list[str]) -> dict[str, object]:
    """Accept the old ``name:=value`` form for tool-specific parameters."""
    result: dict[str, object] = {}
    for value in values:
        if ':=' not in value:
            raise ValueError(f'unsupported hardware-tool argument: {value}')
        name, raw = value.split(':=', 1)
        if name == 'once':
            if raw.lower() not in ('true', 'false'):
                raise ValueError(f'once must be true or false, got {raw!r}')
            result[name] = raw.lower() == 'true'
        elif name in ('print_rate_hz', 'query_rate_hz', 'startup_timeout_s'):
            result[name] = float(raw)
        else:
            raise ValueError(f'unsupported feedback parameter: {name}')
    return result


def main(argv=None) -> int:
    args, unknown = _parser().parse_known_args(argv)
    default_config, default_robot, default_name = _defaults()
    config_root = args.config_root or default_config
    robot_root = args.robot_root or default_robot
    robot_name = args.robot_name or default_name

    try:
        paths, parameters = merged_hardware_parameters(config_root, robot_root, robot_name)
        if args.tool == 'set-zero' and not (-1 <= args.motor_index <= 11):
            raise ValueError('motor-index must be -1 or in the range 0..11')
        overrides = _launch_overrides(unknown)
        if args.tool == 'feedback':
            parameters.update({
                key: value for key, value in {
                    'once': overrides.get('once', args.once) if (args.once or 'once' in overrides) else None,
                    'print_rate_hz': args.print_rate_hz,
                    'query_rate_hz': args.query_rate_hz,
                    'startup_timeout_s': args.startup_timeout_s,
                }.items() if value is not None
            })
            parameters.update({
                key: value for key, value in overrides.items()
                if key != 'once'
            })
        elif unknown:
            raise ValueError('set-zero does not accept launch parameter overrides')
    except (OSError, ValueError) as error:
        print(f'quadruped_config: {error}', file=sys.stderr)
        return 2

    executable = 'motor_set_zero' if args.tool == 'set-zero' else 'motor_feedback'
    launch_package = 'livelybot_bringup'
    with tempfile.TemporaryDirectory(prefix='quadruped-hardware-') as directory:
        params_file = ros_parameter_file(parameters, Path(directory) / 'params.yaml')
        command = [
            'ros2', 'launch', launch_package, f'{executable}.launch.py',
            f'params_file:={params_file}',
        ]
        if args.tool == 'set-zero':
            command.append(f'motor_index:={args.motor_index}')
        return subprocess.call(command)

