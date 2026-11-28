"""小程序 BLE 指令到四足部署 ROS 接口的桥接节点。"""

from __future__ import annotations

import math
import re
import threading
import time
from collections.abc import Callable

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sim2real_msg.msg import Joy, RobotStatus


_STICK_RE = re.compile(r"X:([+-]?\d+(?:\.\d+)?),Y:([+-]?\d+(?:\.\d+)?),Z:([+-]?\d+(?:\.\d+)?)")
_PULSE_FIELDS = {
    "stand": ("lt", "rt", "start"),
    "sit": ("back",),
    "estop": ("center",),
    "gait_toggle": ("lb",),
    "handstand": ("lt", "rt", "lb"),
    "inverted": ("lt", "rt", "rb"),
    "flip_front": ("lt", "rt", "y"),
    "flip_right": ("lt", "rt", "b"),
    "flip_left": ("lt", "rt", "x"),
    "flip_back": ("lt", "rt", "a"),
}


class QuadrupedBleBridge(Node):
    """发布 `/joy_msg` 并订阅部署节点的 `/quadruped/status`。"""

    def __init__(self) -> None:
        super().__init__("quadruped_ble")
        self.declare_parameter("publish_rate_hz", 20.0)
        self.declare_parameter("stick_timeout_sec", 0.25)
        self.declare_parameter("pulse_duration_sec", 0.20)
        self.declare_parameter("link_timeout_sec", 2.0)
        self.declare_parameter("status_timeout_sec", 0.5)
        rate = float(self.get_parameter("publish_rate_hz").value)
        self._stick_timeout = float(self.get_parameter("stick_timeout_sec").value)
        self._pulse_duration = float(self.get_parameter("pulse_duration_sec").value)
        self._link_timeout = float(self.get_parameter("link_timeout_sec").value)
        self._status_timeout = float(self.get_parameter("status_timeout_sec").value)
        if rate < 10.0 or self._stick_timeout <= 0.0 or self._pulse_duration <= 0.0 or self._link_timeout <= 0.0 or self._status_timeout <= 0.0:
            raise ValueError("BLE publish and timeout parameters must be positive; publish_rate_hz must be >= 10")

        self._publisher = self.create_publisher(Joy, "/joy_msg", 32)
        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._status_subscription = self.create_subscription(
            RobotStatus, "/quadruped/status", self._on_status, status_qos
        )
        self._timer = self.create_timer(1.0 / rate, self._publish)
        self._lock = threading.Lock()
        self._connected = False
        self._last_link_activity = 0.0
        self._stick = (0.0, 0.0, 0.0)
        self._stick_updated = 0.0
        self._pulse_fields: tuple[str, ...] = ()
        self._pulse_until = 0.0
        self._status: RobotStatus | None = None
        self._status_updated = 0.0
        self._status_listener: Callable[[RobotStatus], None] | None = None
        self._disconnect_listener: Callable[[str], None] | None = None
        self._next_publisher_check = 0.0

    def _other_input_publishers(self) -> list[str]:
        return sorted({
            info.node_name for info in self.get_publishers_info_by_topic("/joy_msg")
            if info.node_name != self.get_name()
        })

    def set_status_listener(self, listener: Callable[[RobotStatus], None]) -> None:
        """注册状态回传回调。

        :param listener: 接收最新 RobotStatus 的回调。
        :return: None。
        """
        self._status_listener = listener

    def set_disconnect_listener(self, listener: Callable[[str], None]) -> None:
        """注册链路看门狗超时回调。

        :param listener: 链路超时时调用的回调。
        :return: None。
        """
        self._disconnect_listener = listener

    def link_connected(self) -> None:
        """标记手机链路已连接并允许发布控制输入。

        :return: None。
        """
        other_publishers = self._other_input_publishers()
        if other_publishers:
            raise RuntimeError("another /joy_msg publisher is active: " + ", ".join(other_publishers))
        with self._lock:
            self._connected = True
            self._last_link_activity = time.monotonic()
            self._stick = (0.0, 0.0, 0.0)
            self._stick_updated = 0.0
            self._pulse_fields = ()
            self._pulse_until = 0.0
            self._next_publisher_check = time.monotonic() + 1.0

    def link_activity(self) -> None:
        """刷新 BLE 下行链路看门狗。

        :return: None。
        """
        with self._lock:
            if not self._connected:
                self._connected = True
            self._last_link_activity = time.monotonic()

    def link_disconnected(self) -> None:
        """停止发布 `/joy_msg`，让部署节点执行手柄失联安全流程。

        :return: None。
        """
        with self._lock:
            self._connected = False
            self._stick = (0.0, 0.0, 0.0)
            self._stick_updated = 0.0
            self._pulse_fields = ()
            self._pulse_until = 0.0

    def update_stick(self, wire: str) -> None:
        """更新小程序摇杆目标。

        :param wire: 已归一化的 `X,Y,Z` 文本。
        :return: None。
        """
        match = _STICK_RE.fullmatch(wire)
        x, y, z = (float(match.group(index)) for index in range(1, 4))
        with self._lock:
            self._stick = (x / 1.8, -y / 1.8, -z / 1.5)
            self._stick_updated = time.monotonic()

    def pulse(self, action: str) -> None:
        """发送一次四足 FSM 按键脉冲。

        :param action: `_PULSE_FIELDS` 中定义的四足动作。
        :return: None。
        """
        fields = _PULSE_FIELDS[action]
        with self._lock:
            self._pulse_fields = fields
            self._pulse_until = time.monotonic() + self._pulse_duration

    def request_gait(self, target: str) -> bool:
        """请求 TROT/RUN 切换。

        :param target: `TROT` 或 `RUN`。
        :return: 已在目标状态或已发出切换脉冲时返回 True。
        """
        status = self.status_snapshot()
        if status is None or status.state_name not in ("TROT", "RUN"):
            return False
        if status.state_name != target:
            self.pulse("gait_toggle")
        return True

    def status_snapshot(self) -> RobotStatus | None:
        """返回最近一次部署状态。

        :return: 最近状态；尚未收到时返回 None。
        """
        with self._lock:
            if self._status is None or time.monotonic() - self._status_updated > self._status_timeout:
                return None
            return self._status

    def _on_status(self, message: RobotStatus) -> None:
        with self._lock:
            self._status = message
            self._status_updated = time.monotonic()
        listener = self._status_listener
        if listener is not None:
            listener(message)

    def _publish(self) -> None:
        now = time.monotonic()
        timed_out = False
        conflict = ""
        with self._lock:
            if not self._connected:
                return
            if now - self._last_link_activity > self._link_timeout:
                self._connected = False
                self._stick = (0.0, 0.0, 0.0)
                self._pulse_fields = ()
                timed_out = True
            elif now >= self._next_publisher_check:
                self._next_publisher_check = now + 1.0
                publishers = self._other_input_publishers()
                if publishers:
                    self._connected = False
                    self._stick = (0.0, 0.0, 0.0)
                    self._pulse_fields = ()
                    conflict = ", ".join(publishers)
            if timed_out:
                fields = ()
                stick = (0.0, 0.0, 0.0)
            else:
                fields = self._pulse_fields if now < self._pulse_until else ()
                if not fields:
                    self._pulse_fields = ()
                stick = self._stick if now - self._stick_updated <= self._stick_timeout else (0.0, 0.0, 0.0)
        if timed_out:
            self.get_logger().warning("[BLE] link watchdog expired; stopped publishing /joy_msg")
            listener = self._disconnect_listener
            if listener is not None:
                listener("LINK_TIMEOUT")
            return
        if conflict:
            self.get_logger().error("[BLE] another /joy_msg publisher became active: " + conflict)
            listener = self._disconnect_listener
            if listener is not None:
                listener("INPUT_CONFLICT:" + conflict)
            return

        message = Joy()
        message.l_vertical, message.l_horizontal, message.r_horizontal = stick
        for field in fields:
            setattr(message, field, 1.0)
        if not all(math.isfinite(value) for value in stick):
            raise ValueError("BLE joystick contains a non-finite value")
        self._publisher.publish(message)


def start_ros_bridge() -> tuple[QuadrupedBleBridge, SingleThreadedExecutor, threading.Thread]:
    """创建并后台运行 ROS 2 bridge。

    :return: `(node, executor, thread)`。
    """
    node = QuadrupedBleBridge()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, name="quadruped-ble-ros", daemon=True)
    thread.start()
    return node, executor, thread
