"""BLE 广播名称持久化。"""

from __future__ import annotations

import os
import re


DEFAULT_DEVICE_NAME = "QD_88888888"
_NAME_RE = re.compile(r"^QD_\d{8}$", re.IGNORECASE)


def load_device_name(path: str, configured: str) -> str:
    """读取持久化名称，不存在时使用配置值。

    :param path: 持久化文件路径。
    :param configured: 参数中的默认名称。
    :return: 有效的 `QD_XXXXXXXX` 名称。
    """
    if os.path.isfile(path):
        with open(path, encoding="utf-8") as stream:
            name = stream.readline().strip().upper()
    else:
        name = configured.strip().upper()
    if not _NAME_RE.fullmatch(name):
        raise ValueError("BLE device name must match QD_XXXXXXXX")
    return name


def save_device_name(path: str, name: str) -> None:
    """原子保存 BLE 广播名称。

    :param path: 持久化文件路径。
    :param name: `QD_XXXXXXXX` 名称。
    :return: None。
    """
    normalized = name.strip().upper()
    if not _NAME_RE.fullmatch(normalized):
        raise ValueError("BLE device name must match QD_XXXXXXXX")
    parent = os.path.dirname(path)
    os.makedirs(parent, exist_ok=True)
    temporary = path + ".tmp"
    with open(temporary, "w", encoding="utf-8") as stream:
        stream.write(normalized + "\n")
    os.replace(temporary, path)
