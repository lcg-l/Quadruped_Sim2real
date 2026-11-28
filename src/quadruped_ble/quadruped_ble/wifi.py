"""通过 NetworkManager 执行小程序 WiFi 配网。"""

from __future__ import annotations

import subprocess


def connect_wifi(ssid: str, password: str) -> tuple[bool, str]:
    """连接指定 WiFi。

    :param ssid: 无线网络名称。
    :param password: 无线网络密码。
    :return: `(成功, 原因)`。
    """
    result = subprocess.run(
        ["nmcli", "-w", "30", "device", "wifi", "connect", ssid, "password", password],
        check=False,
        capture_output=True,
        text=True,
        timeout=45.0,
    )
    if result.returncode == 0:
        return True, "ok"
    output = result.stderr if result.stderr else result.stdout
    reason = output.strip().splitlines()[0]
    return False, reformat_reason(reason)


def reformat_reason(reason: str) -> str:
    """将 nmcli 错误压缩成单行协议字段。

    :param reason: nmcli 输出首行。
    :return: 最长 60 字符的下划线文本。
    """
    return "_".join(reason.split())[:60]
