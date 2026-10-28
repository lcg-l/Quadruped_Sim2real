from pathlib import Path
import sys
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from quadruped_deploy_launch.config import boolean, flatten, load_parameters, read_yaml

ROOT = Path(__file__).resolve().parents[3]
CONFIG = ROOT / 'config'
ROBOT = ROOT / 'robot'


def test_shared_configuration_preserves_topology_and_safety_gates():
    params = load_parameters(CONFIG / 'devices.yaml', CONFIG / 'hardware.yaml',
                             ROBOT / 'ri_4530/hardware/config.yaml',
                             ROBOT / 'ri_4530/software/config.yaml',
                             CONFIG / 'joy.yaml')
    ports = read_yaml(CONFIG / 'devices.yaml')['robot']['Serial_Ports']
    assert params['robot.Serial_Ports.ids'] == [v['serial_id'] for v in ports]
    assert params['robot.Serial_Ports.ports'] == [v['port'] for v in ports]
    assert len(params['direction']) == len(params['joint_names']) == 12
    assert params['robot.CANboard.No_1_CANboard.CANport.CANport_1.motor.motor1.id'] == 1
    for key in ('command_protocol_verified', 'torque_limit_verified',
                'watchdog_verified', 'rl_control_gains_verified'):
        assert params['runtime_validation.' + key] is False
    assert params['motor_protection.feedback_mode_verified'] is False
    assert params['joystick.trigger_pressed_when_negative'] is False


def test_robot_profiles_select_explicitly_and_share_current_contract():
    ri_4530 = read_yaml(ROBOT / 'ri_4530/hardware/config.yaml')
    ri_5036 = read_yaml(ROBOT / 'ri_5036/hardware/config.yaml')
    assert ri_4530['robot']['robot_name'] == 'ri_4530'
    assert ri_5036['robot']['robot_name'] == 'ri_5036'
    assert ri_4530['robot']['CANboard']
    common = read_yaml(CONFIG / 'hardware.yaml')
    assert len(common['joint_names']) == 12
    assert 'direction' not in common
    software_4530 = read_yaml(ROBOT / 'ri_4530/software/config.yaml')
    software_5036 = read_yaml(ROBOT / 'ri_5036/software/config.yaml')
    assert software_4530['sit_angles'] and software_5036['sit_angles']
    assert 'kp' in ri_4530 and 'kp' in ri_5036
    assert ri_5036['robot']['CANboard']['No_1_CANboard']['CANport']['CANport_1']['motor']['motor1']['type'] == '5036_30'


def test_numeric_array_normalization_and_empty_optional_array():
    assert flatten({'gain': [1, 2.5]}) == {'gain': [1.0, 2.5]}
    assert flatten({'direction': [1, -1]}) == {'direction': [1, -1]}
    assert flatten({'modes': []}) == {}
    for value in ([True, 1], [{'id': 1}], [1, '2']):
        with pytest.raises(ValueError):
            flatten({'bad': value})


def test_rejects_invalid_binding_and_boolean():
    with pytest.raises(ValueError):
        flatten({'robot': {'Serial_Ports': [{'serial_id': True, 'role': 'FL', 'port': '/dev/x'}]}})
    assert boolean('false') is False
    with pytest.raises(ValueError):
        boolean('yes')
