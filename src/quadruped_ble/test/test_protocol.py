"""四足 BLE 文本协议单元测试。"""

import pytest

from quadruped_ble.protocol import CommandKind, parse_command


@pytest.mark.parametrize(
    ("wire", "kind", "payload"),
    [
        (b"M_default", CommandKind.HANDSHAKE, "M_default"),
        (b"LT+RT+start", CommandKind.ACTION, "stand"),
        (b"BACK", CommandKind.ACTION, "sit"),
        (b"center", CommandKind.ACTION, "estop"),
        (b"LT+RT+Y", CommandKind.ACTION, "flip_front"),
        (b"LT+RT+B", CommandKind.ACTION, "flip_right"),
        (b"LT+RT+X", CommandKind.ACTION, "flip_left"),
        (b"LT+RT+A", CommandKind.ACTION, "flip_back"),
        (b"LB", CommandKind.ACTION, "roll_left"),
        (b"RB", CommandKind.ACTION, "roll_right"),
        (b"rename HT_12345678", CommandKind.RENAME, "QD_12345678"),
    ],
)
def test_control_commands(wire, kind, payload):
    command = parse_command(wire)
    assert command.kind == kind
    assert command.payload == payload


def test_stick_is_clamped_and_normalized():
    command = parse_command(b"X:3,Y:-3,Z:2,N:4")
    assert command.kind == CommandKind.STICK
    assert command.payload == "X:1.80,Y:-1.80,Z:1.50"


def test_removed_commands_are_rejected():
    for wire in (b"neck0", b"locate_face ON", b"PULL ON", b"M_resetzero", b"POL:amp", b"MP ON", b"MP OFF", b"LT ON", b"LT OFF", b"GAIT ON", b"GAIT OFF"):
        assert parse_command(wire).kind == CommandKind.UNKNOWN


def test_auth_token():
    command = parse_command(b"AUTH 0123456789abcdef0123456789abcdef")
    assert command.kind == CommandKind.AUTH
    assert command.payload == "0123456789abcdef0123456789abcdef"


def test_wifi_credentials_are_preserved():
    command = parse_command(b'WIFI "Robot Lab" "password 123"')
    assert command.kind == CommandKind.WIFI
    assert command.payload == "Robot Lab\x1epassword 123"


def test_oversized_packet_fails_fast():
    with pytest.raises(ValueError, match="exceeds"):
        parse_command(b"x" * 201)
