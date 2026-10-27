"""Convert the shared, ROS-independent YAML into node-local ROS 2 parameters."""
from pathlib import Path
import yaml


def read_yaml(path):
    with Path(path).open(encoding='utf-8') as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError(f'{path}: expected a YAML mapping')
    return data


def flatten(data, prefix=''):
    result = {}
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
                    raise ValueError('Each serial binding needs integer serial_id and string role/port')
                ids.append(entry['serial_id'])
                roles.append(entry['role'])
                ports.append(entry['port'])
            result.update({name + '.ids': ids, name + '.roles': roles, name + '.ports': ports})
        elif isinstance(value, dict):
            result.update(flatten(value, name))
        elif isinstance(value, list):
            if not value:  # No untyped empty arrays in ROS 2; optional lists default empty.
                continue
            # The joystick adapter consumes these structured mappings from
            # the YAML file itself; ROS 2 parameters only accept scalar
            # arrays, so do not forward this adapter-owned description.
            if name.startswith('teleop.') and name.endswith('.axis_mappings'):
                continue
            if all(type(x) in (int, float) for x in value) and any(type(x) is float for x in value):
                value = [float(x) for x in value]
            if len({type(x) for x in value}) != 1 or any(type(x) not in (str, bool, int, float) for x in value):
                raise ValueError(f'{name}: ROS 2 requires a homogeneous scalar array')
            result[name] = value
        elif type(value) in (str, bool, int, float):
            result[name] = value
        else:
            raise ValueError(f'{name}: unsupported ROS 2 parameter value {value!r}')
    return result


def load_parameters(*paths):
    result = {}
    for path in paths:
        result.update(flatten(read_yaml(path)))
    return result


def boolean(value):
    if value.lower() not in ('true', 'false'):
        raise ValueError(f'Expected true/false, got {value!r}')
    return value.lower() == 'true'
