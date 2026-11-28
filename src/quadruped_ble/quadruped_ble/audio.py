"""固定提示音和系统音量控制。"""

from __future__ import annotations

import os
import queue
import shutil
import subprocess
import threading

from ament_index_python.packages import get_package_share_directory


_PROMPTS = {
    "ble_ready": "ble_ready.wav",
    "ble_connected": "ble_connected.wav",
    "ble_disconnected": "ble_disconnected.wav",
    "stand": "auto_stand.wav",
    "sit": "squat.wav",
    "gait_on": "walk_mode.wav",
    "gait_off": "stand_mode.wav",
    "sound_on": "sound_on.wav",
    "sound_off": "sound_off.wav",
    "wifi_changed": "wifi_changed.wav",
    "wifi_connected": "wifi_connected.wav",
    "wifi_disconnected": "wifi_disconnected.wav",
}


class AudioController:
    """串行播放提示音并设置系统主音量。"""

    def __init__(self, enabled: bool) -> None:
        self._enabled = enabled
        self._prompts_enabled = True
        self._assets = os.path.join(get_package_share_directory("quadruped_ble"), "assets")
        self._player = shutil.which("aplay")
        if self._player is None:
            self._player = shutil.which("paplay")
        if self._enabled and self._player is None:
            raise RuntimeError("voice_enabled requires aplay or paplay")
        self._queue: queue.Queue[str | None] = queue.Queue()
        self._thread = threading.Thread(target=self._worker, name="quadruped-ble-audio", daemon=True)
        self._thread.start()

    def play(self, prompt: str, force: bool = False) -> None:
        """将固定提示音加入队列。

        :param prompt: `_PROMPTS` 中的提示标识。
        :param force: 忽略提示音开关。
        :return: None。
        """
        if self._enabled and self._player and (force or self._prompts_enabled):
            self._queue.put(_PROMPTS[prompt])

    def set_prompts(self, enabled: bool) -> None:
        """切换提示音。

        :param enabled: 是否启用后续提示音。
        :return: None。
        """
        if enabled:
            self._prompts_enabled = True
            self.play("sound_on", force=True)
        else:
            self.play("sound_off", force=True)
            self._prompts_enabled = False

    def set_volume(self, percent: int) -> bool:
        """设置 PulseAudio 主音量。

        :param percent: 0 到 100。
        :return: amixer 成功时返回 True。
        """
        result = subprocess.run(
            ["amixer", "-D", "pulse", "sset", "Master", f"{percent}%"],
            check=False,
            capture_output=True,
            timeout=3.0,
        )
        return result.returncode == 0

    def stop(self) -> None:
        """停止音频工作线程。

        :return: None。
        """
        self._queue.put(None)
        self._thread.join(timeout=2.0)

    def _worker(self) -> None:
        while True:
            filename = self._queue.get()
            if filename is None:
                return
            path = os.path.join(self._assets, filename)
            arguments = [self._player]
            if os.path.basename(self._player) == "aplay":
                arguments.append("-q")
            subprocess.run([*arguments, path], check=True, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
