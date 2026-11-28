"""FFE1 文本协议解析与四足控制动作定义。"""

from __future__ import annotations

import re
import shlex
from dataclasses import dataclass
from enum import Enum


MAX_PACKET_BYTES = 200
STICK_XY_LIMIT = 1.8
STICK_Z_LIMIT = 1.5

_STICK_RE = re.compile(
    r"^X:\s*([+-]?\d+(?:\.\d+)?)\s*,\s*Y:\s*([+-]?\d+(?:\.\d+)?)\s*,\s*Z:\s*([+-]?\d+(?:\.\d+)?)"
    r"(?:\s*,\s*N:\s*\d+)?\s*$",
    re.IGNORECASE,
)
_VOLUME_RE = re.compile(r"^V\s+(\d{1,3})$", re.IGNORECASE)
_RENAME_RE = re.compile(r"^rename\s+((?:QD|HT)_\d{8})$", re.IGNORECASE)
_AUTH_RE = re.compile(r"^AUTH\s+([A-Fa-f0-9]{32,128})$")


class CommandKind(str, Enum):
    """小程序上行指令类别。"""

    HEARTBEAT = "heartbeat"
    AUTH = "auth"
    HANDSHAKE = "handshake"
    STICK = "stick"
    ACTION = "action"
    GAIT = "gait"
    SOUND = "sound"
    VOLUME = "volume"
    WIFI = "wifi"
    RENAME = "rename"
    UNKNOWN = "unknown"


@dataclass(frozen=True)
class Command:
    """一条已归一化的小程序指令。"""

    kind: CommandKind
    payload: str
    wire: str


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def parse_wifi_command(text: str) -> tuple[str, str]:
    """解析 ``WIFI <SSID> <PASSWORD>``，格式错误时抛出 ValueError。"""
    rest = re.fullmatch(r"WIFI\s+(.+)", text.strip(), re.IGNORECASE).group(1)
    if re.search(r"[\"']", rest):
        parts = shlex.split(rest, posix=True)
        if len(parts) < 2:
            raise ValueError("WIFI requires SSID and password")
        ssid, password = parts[0], " ".join(parts[1:])
    else:
        parts = rest.split()
        if len(parts) < 2:
            raise ValueError("WIFI requires SSID and password")
        ssid, password = " ".join(parts[:-1]), parts[-1]
    if not 1 <= len(ssid) <= 32 or not 1 <= len(password) <= 63:
        raise ValueError("WIFI credentials length is invalid")
    return ssid, password


def parse_command(data: bytes) -> Command:
    """解析 FFE1 数据；不支持的旧机器人命令归为 UNKNOWN。"""
    if len(data) > MAX_PACKET_BYTES:
        raise ValueError("BLE packet exceeds 200 bytes")
    text = data.decode("utf-8").replace("\x00", "").replace("\r", "").replace("\n", "").strip()
    if not text:
        raise ValueError("BLE packet is empty")
    if text == "1":
        return Command(CommandKind.HEARTBEAT, "1", "1")
    auth = _AUTH_RE.fullmatch(text)
    if auth:
        return Command(CommandKind.AUTH, auth.group(1).lower(), "AUTH")
    if text.lower() == "m_default":
        return Command(CommandKind.HANDSHAKE, "M_default", "M_default")
    stick = _STICK_RE.fullmatch(text)
    if stick:
        x = _clamp(float(stick.group(1)), STICK_XY_LIMIT)
        y = _clamp(float(stick.group(2)), STICK_XY_LIMIT)
        z = _clamp(float(stick.group(3)), STICK_Z_LIMIT)
        wire = f"X:{x:.2f},Y:{y:.2f},Z:{z:.2f}"
        return Command(CommandKind.STICK, wire, wire)

    normalized = re.sub(r"\s+", " ", text).strip()
    upper = normalized.upper()
    action_aliases = {
        "ST:STANDING": "stand",
        "ST:START": "stand",
        "LT+RT+START": "stand",
        "ST:SIT": "sit",
        "ST:STOP": "sit",
        "BACK": "sit",
        "M_PROTECT": "estop",
        "CENTER": "estop",
        "LT+RT+B": "flip_right",
        "LB": "gait_toggle",
        "LT+RT+LB": "handstand",
        "LT+RT+Y": "flip_front",
        "LT+RT+X": "flip_left",
        "LT+RT+RB": "inverted",
        "LT+RT+A": "flip_back",
        "HANDSTAND": "handstand",
        "FLIP FRONT": "flip_front",
        "FLIP LEFT": "flip_left",
        "FLIP RIGHT": "flip_right",
        "FLIP BACK": "flip_back",
    }
    if upper in action_aliases:
        return Command(CommandKind.ACTION, action_aliases[upper], normalized)
    if upper == "GAIT ON":
        return Command(CommandKind.GAIT, "RUN", "GAIT ON")
    if upper == "GAIT OFF":
        return Command(CommandKind.GAIT, "TROT", "GAIT OFF")
    if upper in ("SOUND ON", "SOUND OFF"):
        return Command(CommandKind.SOUND, upper.rsplit(" ", 1)[1], normalized)
    volume = _VOLUME_RE.fullmatch(normalized)
    if volume:
        value = max(0, min(100, int(volume.group(1))))
        return Command(CommandKind.VOLUME, str(value), f"V {value}")
    rename = _RENAME_RE.fullmatch(normalized)
    if rename:
        name = "QD_" + rename.group(1)[3:]
        return Command(CommandKind.RENAME, name, f"rename {name}")
    if upper.startswith("WIFI "):
        ssid, password = parse_wifi_command(normalized)
        return Command(CommandKind.WIFI, ssid + "\x1e" + password, "WIFI")
    return Command(CommandKind.UNKNOWN, normalized, normalized)
