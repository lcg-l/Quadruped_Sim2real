"""Shared YAML and robot-profile loading for ROS 2 launch entry points."""

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Optional, Union

import yaml


PathLike = Union[str, Path]


@dataclass(frozen=True)
class RobotConfigPaths:
    """Resolved paths for one robot profile."""

    name: str
    root: Path
    hardware: Path
    software: Path
    trot_policy: Path
    run_policy: Path
    flip_policy: Path


def read_yaml(path: PathLike) -> Dict[str, Any]:
    """Read one YAML mapping and reject malformed top-level values."""
    path = Path(path)
    with path.open(encoding='utf-8') as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError(f'{path}: expected a YAML mapping')
    return data


def flatten(data: Dict[str, Any], prefix: str = '') -> Dict[str, Any]:
    """Flatten project YAML into ROS 2 parameter names.

    The conversion intentionally preserves the existing parameter contract,
    including the special serial-port representation used by the hardware SDK.
    """
    result: Dict[str, Any] = {}
    for key, value in data.items():
        name = f'{prefix}.{key}' if prefix else str(key)
        if name == 'robot.Serial_Ports':
            if not isinstance(value, list) or not value:
                raise ValueError('robot.Serial_Ports must contain explicit port bindings')
            ids, roles, ports = [], [], []
            for entry in value:
                if (not isinstance(entry, dict) or type(entry.get('serial_id')) is not int
                        or not isinstance(entry.get('role'), str)
                        or not isinstance(entry.get('port'), str)):
                    raise ValueError(
                        'Each serial binding needs integer serial_id and string role/port')
                ids.append(entry['serial_id'])
                roles.append(entry['role'])
                ports.append(entry['port'])
            result.update({
                name + '.ids': ids,
                name + '.roles': roles,
                name + '.ports': ports,
            })
        elif isinstance(value, dict):
            result.update(flatten(value, name))
        elif isinstance(value, list):
            if not value:
                continue
            if name.startswith('teleop.') and name.endswith('.axis_mappings'):
                continue
            if (all(type(item) in (int, float) for item in value)
                    and any(type(item) is float for item in value)):
                value = [float(item) for item in value]
            if (len({type(item) for item in value}) != 1
                    or any(type(item) not in (str, bool, int, float) for item in value)):
                raise ValueError(f'{name}: ROS 2 requires a homogeneous scalar array')
            result[name] = value
        elif type(value) in (str, bool, int, float):
            result[name] = value
        else:
            raise ValueError(f'{name}: unsupported ROS 2 parameter value {value!r}')
    return result


def load_parameters(*paths: PathLike) -> Dict[str, Any]:
    """Load and merge YAML files in order, preserving last-file-wins behavior."""
    result: Dict[str, Any] = {}
    for path in paths:
        result.update(flatten(read_yaml(path)))
    return result


def boolean(value: str) -> bool:
    """Parse a strict textual boolean used by launch arguments."""
    if value.lower() not in ('true', 'false'):
        raise ValueError(f'Expected true/false, got {value!r}')
    return value.lower() == 'true'


def discover_robot_names(robot_root: PathLike) -> list[str]:
    """Return robot profile directory names without a hard-coded allow-list."""
    root = Path(robot_root)
    if not root.is_dir():
        raise ValueError(f'{root}: robot directory does not exist')
    return sorted(
        path.name for path in root.iterdir()
        if (path / 'hardware' / 'config.yaml').is_file()
    )


def resolve_robot_paths(
    robot_root: PathLike,
    robot_name: Optional[str] = None,
) -> RobotConfigPaths:
    """Resolve and validate a robot profile from the robot directory.

    ``robot_root`` may point either to the robot collection (``.../robot``) or
    to one concrete profile (``.../robot/ri_4530``). When no name is supplied,
    a concrete root uses its directory name; a collection with one profile is
    selected automatically. Multiple profiles require an explicit name.
    """
    supplied = Path(robot_root).expanduser()
    if not supplied.exists():
        raise ValueError(f'{supplied}: robot path does not exist')
    collection = supplied if supplied.is_dir() else supplied.parent

    if robot_name:
        if ((supplied / 'hardware' / 'config.yaml').is_file()
                and supplied.name == robot_name):
            profile = supplied
        elif (supplied / 'hardware' / 'config.yaml').is_file():
            profile = supplied.parent / robot_name
        else:
            profile = supplied / robot_name
    elif (supplied / 'hardware' / 'config.yaml').is_file():
        profile = supplied
        robot_name = supplied.name
    else:
        names = discover_robot_names(supplied)
        if len(names) != 1:
            raise ValueError(
                f'{supplied}: robot_name is required; available profiles: {", ".join(names)}')
        robot_name = names[0]
        profile = supplied / robot_name

    if not robot_name or not profile.is_dir():
        available = discover_robot_names(collection)
        raise ValueError(
            f'{robot_name or profile.name}: robot profile does not exist under {collection}; '
            f'available profiles: {", ".join(available)}')

    paths = RobotConfigPaths(
        name=robot_name,
        root=profile,
        hardware=profile / 'hardware' / 'config.yaml',
        software=profile / 'software' / 'config.yaml',
        trot_policy=profile / 'policy' / 'locomotion' / 'trot' / 'config.yaml',
        run_policy=profile / 'policy' / 'locomotion' / 'run' / 'config.yaml',
        flip_policy=profile / 'policy' / 'flips' / 'config.yaml',
    )
    if not paths.hardware.is_file():
        raise ValueError(f'{paths.name}: missing hardware config {paths.hardware}')
    return paths


def merged_hardware_parameters(
    config_root: PathLike,
    robot_root: PathLike,
    robot_name: Optional[str] = None,
) -> tuple[RobotConfigPaths, Dict[str, Any]]:
    """Return the existing devices + robot hardware parameter composition."""
    paths = resolve_robot_paths(robot_root, robot_name)
    config_root = Path(config_root).expanduser()
    devices_path = config_root / 'devices.yaml'
    if not devices_path.is_file():
        raise ValueError(f'missing devices config {devices_path}')
    return paths, load_parameters(devices_path, paths.hardware)


def ros_parameter_file(parameters: Dict[str, Any], path: PathLike) -> Path:
    """Write a standard ROS 2 wildcard parameter file and return its path."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', encoding='utf-8') as stream:
        yaml.safe_dump(
            {'/**': {'ros__parameters': parameters}},
            stream,
            sort_keys=False,
            allow_unicode=True,
        )
    return path

