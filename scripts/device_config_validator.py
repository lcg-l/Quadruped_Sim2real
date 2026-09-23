#!/usr/bin/env python3
"""Fail-closed validation for powered deployment device identities."""

import argparse
import glob
import os
import re
import stat
import sys
from typing import Callable, Dict, List, Mapping, Sequence, Tuple

import yaml


class DeviceConfigError(ValueError):
    pass


SERIAL_PREFIXES: Tuple[str, ...] = (
    "/dev/serial/by-id/",
    "/dev/serial/by-path/",
)
JOYSTICK_PREFIXES: Tuple[str, ...] = (
    "/dev/input/by-id/",
    "/dev/input/by-path/",
)


def _stable_path(value: object, prefixes: Sequence[str], label: str) -> str:
    if not isinstance(value, str) or not value:
        raise DeviceConfigError(f"{label} must be a non-empty string")
    if not os.path.isabs(value) or not any(value.startswith(p) for p in prefixes):
        namespaces = " or ".join(prefixes)
        raise DeviceConfigError(f"{label} must be an absolute {namespaces} entry")
    if "CONFIGURE_" in value:
        raise DeviceConfigError(f"{label} still contains a CONFIGURE_ placeholder")
    if any(part in ("", ".", "..") for part in value.split("/")[1:]) or any(
        token in value for token in ("*", "?", "[")
    ):
        raise DeviceConfigError(f"{label} must not contain traversal or glob syntax")
    if "\n" in value or "\r" in value or "\t" in value:
        raise DeviceConfigError(f"{label} contains unsupported whitespace")
    return value


def resolve_character_device(path: str, label: str) -> str:
    if not os.path.lexists(path):
        raise DeviceConfigError(f"{label} does not exist: {path}")
    resolved = os.path.realpath(path)
    try:
        mode = os.stat(resolved).st_mode
    except OSError as exc:
        raise DeviceConfigError(f"{label} cannot be inspected: {path}: {exc}") from exc
    if not stat.S_ISCHR(mode):
        raise DeviceConfigError(f"{label} is not a character device: {path}")
    return resolved


Resolver = Callable[[str, str], str]


def _serial_prefix(value: object, label: str) -> str:
    if not isinstance(value, str) or not value:
        raise DeviceConfigError(f"{label} must be a non-empty string")
    if not os.path.isabs(value) or not value.startswith("/dev/"):
        raise DeviceConfigError(f"{label} must be an absolute /dev prefix")
    if value.endswith("/") or any(part in ("", ".", "..") for part in value.split("/")[1:]):
        raise DeviceConfigError(f"{label} must be a directory-free device prefix")
    if any(token in value for token in ("*", "?", "[")):
        raise DeviceConfigError(f"{label} must not contain glob syntax")
    if "CONFIGURE_" in value or any(char in value for char in "\n\r\t"):
        raise DeviceConfigError(f"{label} contains an invalid placeholder or whitespace")
    if not os.path.basename(value):
        raise DeviceConfigError(f"{label} must include a device name prefix")
    return value


def _device_sort_key(path: str) -> Tuple[object, ...]:
    return tuple(
        int(part) if part.isdigit() else part
        for part in re.split(r"(\d+)", path)
    )


def _validate_serial_prefix(
    prefix: object, resolver: Resolver
) -> List[str]:
    value = _serial_prefix(prefix, "robot.Serial_Type")
    candidates = sorted(glob.glob(value + "*"), key=_device_sort_key)
    if len(candidates) != 4:
        raise DeviceConfigError(
            "robot.Serial_Type must resolve to exactly four motor controllers"
        )

    resolved_paths = set()
    for index, path in enumerate(candidates):
        resolved = resolver(path, f"robot.Serial_Type[{index}]")
        if resolved in resolved_paths:
            raise DeviceConfigError(
                "robot.Serial_Type entries resolve to the same device"
            )
        resolved_paths.add(resolved)
    return candidates


def validate_motor_ports(
    document: Mapping[str, object], resolver: Resolver = resolve_character_device
) -> List[str]:
    robot = document.get("robot")
    if not isinstance(robot, Mapping):
        raise DeviceConfigError("robot mapping is missing")
    if robot.get("Serial_Type") is not None:
        return _validate_serial_prefix(robot.get("Serial_Type"), resolver)
    entries = robot.get("Serial_Ports")
    if not isinstance(entries, list) or len(entries) != 4:
        raise DeviceConfigError("robot.Serial_Ports must contain exactly four bindings")

    by_id: Dict[int, str] = {}
    roles = set()
    configured_paths = set()
    resolved_paths = set()
    for index, entry in enumerate(entries):
        label = f"robot.Serial_Ports[{index}]"
        if not isinstance(entry, Mapping):
            raise DeviceConfigError(f"{label} must be a mapping")
        serial_id = entry.get("serial_id")
        role = entry.get("role")
        if isinstance(serial_id, bool) or not isinstance(serial_id, int):
            raise DeviceConfigError(f"{label}.serial_id must be an integer")
        if serial_id < 1 or serial_id > 4 or serial_id in by_id:
            raise DeviceConfigError(f"{label}.serial_id is out of range or duplicated")
        if not isinstance(role, str) or not role or role in roles:
            raise DeviceConfigError(f"{label}.role is empty or duplicated")
        port = _stable_path(entry.get("port"), SERIAL_PREFIXES, f"{label}.port")
        if port in configured_paths:
            raise DeviceConfigError(f"{label}.port duplicates another configured path")
        resolved = resolver(port, f"{label}.port")
        if resolved in resolved_paths:
            raise DeviceConfigError(
                f"{label}.port resolves to the same device as another binding"
            )
        by_id[serial_id] = port
        roles.add(role)
        configured_paths.add(port)
        resolved_paths.add(resolved)

    if set(by_id) != {1, 2, 3, 4}:
        raise DeviceConfigError("robot.Serial_Ports serial_id values must be 1..4")
    return [by_id[serial_id] for serial_id in range(1, 5)]


def validate_joystick(
    document: Mapping[str, object], resolver: Resolver = resolve_character_device
) -> str:
    joystick = _stable_path(document.get("dev"), JOYSTICK_PREFIXES, "dev")
    if not joystick.endswith("-joystick") or "event" in os.path.basename(joystick).lower():
        raise DeviceConfigError("dev must name a persistent *-joystick entry")
    resolver(joystick, "dev")
    return joystick


def load_config(path: str) -> Mapping[str, object]:
    try:
        with open(path, "r", encoding="utf-8") as stream:
            document = yaml.safe_load(stream)
    except (OSError, yaml.YAMLError) as exc:
        raise DeviceConfigError(f"cannot load device config {path}: {exc}") from exc
    if not isinstance(document, Mapping):
        raise DeviceConfigError("device config root must be a mapping")
    return document


def main(argv: Sequence[str] = None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    parser.add_argument(
        "--mode", choices=("deploy", "motors-only"), default="deploy"
    )
    args = parser.parse_args(argv)

    try:
        document = load_config(args.config)
        paths = validate_motor_ports(document)
        if args.mode == "deploy":
            joystick = validate_joystick(document)
            joystick_target = os.path.realpath(joystick)
            motor_targets = {os.path.realpath(path) for path in paths}
            if joystick_target in motor_targets:
                raise DeviceConfigError("dev resolves to a configured motor controller")
            paths.append(joystick)
    except DeviceConfigError as exc:
        print(f"device configuration rejected: {exc}", file=sys.stderr)
        return 2

    for path in paths:
        print(path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
