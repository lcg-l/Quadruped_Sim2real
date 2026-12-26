"""Shared configuration utilities for quadruped ROS 2 entry points."""

from .config import (
    RobotConfigPaths,
    boolean,
    detect_target_platform,
    discover_robot_names,
    flatten,
    load_device_parameters,
    load_parameters,
    merged_hardware_parameters,
    read_yaml,
    resolve_robot_paths,
    ros_parameter_file,
)

__all__ = [
    'RobotConfigPaths',
    'boolean',
    'detect_target_platform',
    'discover_robot_names',
    'flatten',
    'load_device_parameters',
    'load_parameters',
    'merged_hardware_parameters',
    'read_yaml',
    'resolve_robot_paths',
    'ros_parameter_file',
]
