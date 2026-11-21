from pathlib import Path

import pytest

from quadruped_config import (
    discover_robot_names,
    flatten,
    load_parameters,
    merged_hardware_parameters,
    resolve_robot_paths,
)


ROOT = Path(__file__).resolve().parents[3]


def test_discovers_profiles_from_hardware_configs():
    assert discover_robot_names(ROOT / 'robot') == ['ri_4530', 'ri_5036']
    assert resolve_robot_paths(ROOT / 'robot', 'ri_5036').root.name == 'ri_5036'
    assert resolve_robot_paths(ROOT / 'robot' / 'ri_4530').name == 'ri_4530'


def test_hardware_merge_preserves_existing_contract():
    _, params = merged_hardware_parameters(ROOT / 'config', ROOT / 'robot', 'ri_4530')
    assert params['robot.Serial_Ports.ids'] == [1, 2, 3, 4]
    assert params['robot.CANboard.No_1_CANboard.CANport.CANport_1.motor.motor1.id'] == 1
    assert params['robot.robot_name'] == 'ri_4530'


def test_flatten_contract_and_validation():
    assert flatten({'gain': [1, 2.5]}) == {'gain': [1.0, 2.5]}
    assert flatten({'direction': [1, -1]}) == {'direction': [1, -1]}
    with pytest.raises(ValueError):
        flatten({'robot': {'Serial_Ports': [{'serial_id': True, 'role': 'FL', 'port': '/dev/x'}]}})


def test_collection_requires_name_when_multiple_profiles_exist(tmp_path):
    for name in ('one', 'two'):
        (tmp_path / name / 'hardware').mkdir(parents=True)
        (tmp_path / name / 'hardware' / 'config.yaml').write_text('{}\n', encoding='utf-8')
    with pytest.raises(ValueError, match='robot_name is required'):
        resolve_robot_paths(tmp_path)


def test_concrete_root_does_not_append_a_second_profile_name():
    paths = resolve_robot_paths(ROOT / 'robot' / 'ri_4530', 'ri_4530')
    assert paths.root == ROOT / 'robot' / 'ri_4530'
    assert paths.trot_policy == paths.root / 'policy' / 'locomotion' / 'trot' / 'config.yaml'
    assert paths.run_policy == paths.root / 'policy' / 'locomotion' / 'run' / 'config.yaml'
