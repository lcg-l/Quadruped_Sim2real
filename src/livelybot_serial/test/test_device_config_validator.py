from __future__ import annotations

from copy import deepcopy
from pathlib import Path
import sys

import pytest


REPO_ROOT = Path(__file__).resolve().parents[3]
SCRIPTS_DIR = REPO_ROOT / "scripts"
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

import device_config_validator as validator  # noqa: E402


def valid_document() -> dict:
    return {
        "robot": {
            "Serial_Ports": [
                {
                    "serial_id": 3,
                    "role": "RL",
                    "port": "/dev/serial/by-id/htdw-rl",
                },
                {
                    "serial_id": 1,
                    "role": "FL",
                    "port": "/dev/serial/by-id/htdw-fl",
                },
                {
                    "serial_id": 4,
                    "role": "RR",
                    "port": "/dev/serial/by-path/pci-rr",
                },
                {
                    "serial_id": 2,
                    "role": "FR",
                    "port": "/dev/serial/by-id/htdw-fr",
                },
            ]
        },
        "dev": "/dev/input/by-id/gamepad-joystick",
    }


def identity_resolver(path: str, _label: str) -> str:
    return path


def test_motor_bindings_are_returned_in_serial_id_order() -> None:
    assert validator.validate_motor_ports(valid_document(), identity_resolver) == [
        "/dev/serial/by-id/htdw-fl",
        "/dev/serial/by-id/htdw-fr",
        "/dev/serial/by-id/htdw-rl",
        "/dev/serial/by-path/pci-rr",
    ]


@pytest.mark.parametrize(
    "invalid_path",
    (
        "/dev/ttyACM0",
        "/dev/serial/by-id/CONFIGURE_HTDW_FL_CONTROLLER",
        "/dev/serial/by-id/../ttyACM0",
        "/dev/serial/by-id/htdw-*",
    ),
)
def test_motor_binding_rejects_unstable_or_placeholder_path(
    invalid_path: str,
) -> None:
    document = valid_document()
    document["robot"]["Serial_Ports"][1]["port"] = invalid_path
    with pytest.raises(validator.DeviceConfigError):
        validator.validate_motor_ports(document, identity_resolver)


def test_motor_binding_rejects_resolved_device_ambiguity() -> None:
    def ambiguous_resolver(path: str, _label: str) -> str:
        if path.endswith(("htdw-fl", "htdw-fr")):
            return "/dev/ttyACM0"
        return path

    with pytest.raises(validator.DeviceConfigError, match="same device"):
        validator.validate_motor_ports(valid_document(), ambiguous_resolver)


def test_reference_serial_prefix_is_enumerated_before_joystick_validation(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    document = valid_document()
    document["robot"] = {"Serial_Type": "/dev/ttyACM"}
    monkeypatch.setattr(
        validator.glob,
        "glob",
        lambda _pattern: [
            "/dev/ttyACM2",
            "/dev/ttyACM0",
            "/dev/ttyACM3",
            "/dev/ttyACM1",
        ],
    )
    assert validator.validate_motor_ports(document, identity_resolver) == [
        "/dev/ttyACM0",
        "/dev/ttyACM1",
        "/dev/ttyACM2",
        "/dev/ttyACM3",
    ]


@pytest.mark.parametrize(
    "joystick",
    (
        "/dev/input/js0",
        "/dev/input/by-id/CONFIGURE_GAMEPAD-joystick",
        "/dev/input/by-id/gamepad-event-joystick",
        "/dev/input/by-id/gamepad-event",
    ),
)
def test_joystick_rejects_enumerated_placeholder_or_wrong_endpoint(
    joystick: str,
) -> None:
    document = valid_document()
    document["dev"] = joystick
    with pytest.raises(validator.DeviceConfigError):
        validator.validate_joystick(document, identity_resolver)


def test_joystick_accepts_persistent_joystick_endpoint() -> None:
    document = deepcopy(valid_document())
    assert validator.validate_joystick(document, identity_resolver) == document["dev"]
