"""BlueZ GATT 服务：FFE1 接收小程序指令，FFE2 回传四足状态。"""

from __future__ import annotations

import hmac
import re
import socket
import subprocess
import threading
from collections.abc import Callable

import dbus
import dbus.exceptions
import dbus.mainloop.glib
import dbus.service
from gi.repository import GLib
import rclpy

from quadruped_ble.audio import AudioController
from quadruped_ble.device_name import load_device_name, save_device_name
from quadruped_ble.protocol import CommandKind, parse_command
from quadruped_ble.ros_bridge import QuadrupedBleBridge, start_ros_bridge
from quadruped_ble.wifi import connect_wifi


SERVICE_UUID = "0000ffe0-0000-1000-8000-00805f9b34fb"
WRITE_UUID = "0000ffe1-0000-1000-8000-00805f9b34fb"
NOTIFY_UUID = "0000ffe2-0000-1000-8000-00805f9b34fb"
BLUEZ = "org.bluez"
OBJECT_MANAGER = "org.freedesktop.DBus.ObjectManager"
PROPERTIES = "org.freedesktop.DBus.Properties"
GATT_MANAGER = "org.bluez.GattManager1"
ADV_MANAGER = "org.bluez.LEAdvertisingManager1"
AGENT_MANAGER = "org.bluez.AgentManager1"
AGENT = "org.bluez.Agent1"
ADAPTER = "org.bluez.Adapter1"
DEVICE = "org.bluez.Device1"
GATT_SERVICE = "org.bluez.GattService1"
GATT_CHARACTERISTIC = "org.bluez.GattCharacteristic1"
ADVERTISEMENT = "org.bluez.LEAdvertisement1"


class PairingAgent(dbus.service.Object):
    """无显示器机器人的 BlueZ Just Works 配对代理。"""

    def __init__(self, bus: dbus.SystemBus) -> None:
        self.path = "/org/quadruped/ble/agent"
        super().__init__(bus, self.path)

    def get_path(self) -> dbus.ObjectPath:
        """返回配对代理路径。"""
        return dbus.ObjectPath(self.path)

    @dbus.service.method(AGENT)
    def Release(self) -> None:
        """处理 BlueZ 释放代理。"""

    @dbus.service.method(AGENT, in_signature="o")
    def RequestAuthorization(self, _device) -> None:
        """允许进入后续应用令牌认证的设备建立加密链路。"""

    @dbus.service.method(AGENT, in_signature="ou")
    def RequestConfirmation(self, _device, _passkey) -> None:
        """接受无显示器设备的 Just Works 配对确认。"""

    @dbus.service.method(AGENT)
    def Cancel(self) -> None:
        """处理 BlueZ 取消当前配对流程。"""

    @dbus.service.method(AGENT, in_signature="os")
    def AuthorizeService(self, _device, uuid: str) -> None:
        """仅授权本包的 FFE0 服务。

        :param _device: BlueZ 设备路径。
        :param uuid: 请求访问的服务 UUID。
        :return: None。
        """
        if uuid.lower() != SERVICE_UUID:
            raise dbus.exceptions.DBusException("org.bluez.Error.Rejected")


class Application(dbus.service.Object):
    """BlueZ GATT 对象管理器根对象。"""

    def __init__(self, bus: dbus.SystemBus) -> None:
        self.path = "/org/quadruped/ble"
        self.services: list[Service] = []
        super().__init__(bus, self.path)

    def get_path(self) -> dbus.ObjectPath:
        """返回 D-Bus 对象路径。"""
        return dbus.ObjectPath(self.path)

    @dbus.service.method(OBJECT_MANAGER, out_signature="a{oa{sa{sv}}}")
    def GetManagedObjects(self):
        """返回 BlueZ 注册所需的完整 GATT 对象树。"""
        objects = {}
        for service in self.services:
            objects[service.get_path()] = service.properties()
            for characteristic in service.characteristics:
                objects[characteristic.get_path()] = characteristic.properties()
        return objects


class Service(dbus.service.Object):
    """FFE0 主服务。"""

    def __init__(self, bus: dbus.SystemBus) -> None:
        self.path = "/org/quadruped/ble/service0"
        self.characteristics: list[Characteristic] = []
        super().__init__(bus, self.path)

    def get_path(self) -> dbus.ObjectPath:
        """返回服务路径。"""
        return dbus.ObjectPath(self.path)

    def properties(self) -> dict:
        """返回服务属性。"""
        return {
            GATT_SERVICE: {
                "UUID": SERVICE_UUID,
                "Primary": True,
                "Characteristics": dbus.Array(
                    [item.get_path() for item in self.characteristics], signature="o"
                ),
            }
        }


class Characteristic(dbus.service.Object):
    """FFE1/FFE2 GATT 特征。"""

    def __init__(
        self,
        bus: dbus.SystemBus,
        index: int,
        uuid: str,
        flags: list[str],
        service: Service,
        write_handler: Callable[[bytes, dict], None] | None = None,
        notify_handler: Callable[[bool], None] | None = None,
    ) -> None:
        self.path = f"/org/quadruped/ble/char{index}"
        self.uuid = uuid
        self.flags = flags
        self.service = service
        self.value = bytearray()
        self.write_handler = write_handler
        self.notify_handler = notify_handler
        super().__init__(bus, self.path)

    def get_path(self) -> dbus.ObjectPath:
        """返回特征路径。"""
        return dbus.ObjectPath(self.path)

    def properties(self) -> dict:
        """返回特征属性。"""
        return {
            GATT_CHARACTERISTIC: {
                "Service": self.service.get_path(),
                "UUID": self.uuid,
                "Flags": dbus.Array(self.flags, signature="s"),
                "Value": dbus.Array(self.value, signature="y"),
            }
        }

    @dbus.service.method(GATT_CHARACTERISTIC, in_signature="a{sv}", out_signature="ay")
    def ReadValue(self, _options):
        """返回最近一次特征值。"""
        return self.value

    @dbus.service.method(GATT_CHARACTERISTIC, in_signature="aya{sv}")
    def WriteValue(self, value, _options) -> None:
        """接收小程序写入。"""
        self.value = bytearray(value)
        self.write_handler(bytes(value), dict(_options))

    @dbus.service.method(GATT_CHARACTERISTIC)
    def StartNotify(self) -> None:
        """启用 FFE2 通知。"""
        self.notify_handler(True)

    @dbus.service.method(GATT_CHARACTERISTIC)
    def StopNotify(self) -> None:
        """停用 FFE2 通知。"""
        self.notify_handler(False)

    def notify(self, payload: bytes) -> None:
        """发送一条 FFE2 通知。

        :param payload: 不超过 180 字节的 UTF-8 数据。
        :return: None。
        """
        self.value = bytearray(payload[:180])
        self.PropertiesChanged(
            GATT_CHARACTERISTIC,
            {"Value": dbus.Array(self.value, signature="y")},
            [],
        )

    @dbus.service.signal(PROPERTIES, signature="sa{sv}as")
    def PropertiesChanged(self, _interface, _changed, _invalidated) -> None:
        """通知 BlueZ 特征值已变化。"""


class Advertisement(dbus.service.Object):
    """FFE0 BLE 外设广播。"""

    def __init__(self, bus: dbus.SystemBus, name: str) -> None:
        self.path = "/org/quadruped/ble/advertisement0"
        self.name = name
        super().__init__(bus, self.path)

    def get_path(self) -> dbus.ObjectPath:
        """返回广播路径。"""
        return dbus.ObjectPath(self.path)

    @dbus.service.method(PROPERTIES, in_signature="s", out_signature="a{sv}")
    def GetAll(self, interface: str):
        """返回广播属性。"""
        if interface != ADVERTISEMENT:
            raise dbus.exceptions.DBusException("org.freedesktop.DBus.Error.InvalidArgs")
        return {
            "Type": "peripheral",
            "LocalName": self.name,
            "ServiceUUIDs": dbus.Array([SERVICE_UUID], signature="s"),
        }

    @dbus.service.method(ADVERTISEMENT)
    def Release(self) -> None:
        """处理 BlueZ 主动释放广播。"""


class GattServer:
    """协调 BlueZ、ROS 2、WiFi、音量和小程序协议。"""

    def __init__(self, bridge: QuadrupedBleBridge) -> None:
        self.bridge = bridge
        self.adapter_name = str(bridge.declare_parameter("adapter", "hci0").value)
        configured_name = str(bridge.declare_parameter("device_name", "QD_88888888").value)
        self.name_file = str(
            bridge.declare_parameter(
                "device_name_file", "/var/lib/quadruped_ble/device_name.conf"
            ).value
        )
        voice_enabled = bool(bridge.declare_parameter("voice_enabled", True).value)
        self.token_file = str(
            bridge.declare_parameter(
                "control_token_file", "/var/lib/quadruped_ble/control_token"
            ).value
        )
        self.name = load_device_name(self.name_file, configured_name)
        with open(self.token_file, encoding="ascii") as stream:
            self.control_token = stream.readline().strip().lower()
        if not re.fullmatch(r"[a-f0-9]{64}", self.control_token):
            raise ValueError("BLE control token must contain exactly 64 hexadecimal characters")
        self.audio = AudioController(voice_enabled)
        self.bus = dbus.SystemBus()
        self.mainloop = GLib.MainLoop()
        self.notify_characteristic: Characteristic | None = None
        self.notify_active = False
        self.authenticated = False
        self.authenticated_device = ""
        self.connected_paths: set[str] = set()
        self.adapter_path = ""
        self.application: Application | None = None
        self.pairing_agent: PairingAgent | None = None
        self.service: Service | None = None
        self.write_characteristic: Characteristic | None = None
        self.advertisement: Advertisement | None = None
        self.last_status_wires: dict[str, str] = {}
        self.deployment_available = False
        self.bridge.set_status_listener(self._status_changed)
        self.bridge.set_disconnect_listener(self._link_timeout)

    def notify(self, text: str) -> None:
        """在 GLib 主线程发送 UTF-8 FFE2 通知。

        :param text: 通知正文。
        :return: None。
        """
        GLib.idle_add(self._notify_now, text.encode("utf-8")[:180])

    def _notify_now(self, payload: bytes) -> bool:
        if self.notify_active:
            self.notify_characteristic.notify(payload)
        return False

    def _on_notify(self, active: bool) -> None:
        self.notify_active = active
        if active:
            self.audio.play("ble_connected")
            self.notify("AUTH REQUIRED")
        else:
            self.authenticated = False
            self.authenticated_device = ""
            self.bridge.link_disconnected()

    def _on_write(self, data: bytes, options: dict) -> None:
        device = str(options["device"])
        try:
            command = parse_command(data)
        except (UnicodeDecodeError, ValueError) as error:
            self.notify(f"ERR:BAD_PACKET:{error}")
            return
        if command.kind == CommandKind.AUTH:
            if self.authenticated and device != self.authenticated_device:
                self.notify("ERR:SESSION_BUSY")
                return
            if not hmac.compare_digest(command.payload, self.control_token):
                self.notify("ERR:AUTH")
                return
            try:
                self.bridge.link_connected()
            except RuntimeError as error:
                self.notify("ERR:INPUT_CONFLICT:" + str(error))
                return
            self.bridge.link_activity()
            self.authenticated = True
            self.authenticated_device = device
            self.notify("AUTH OK")
            self._send_snapshot()
            return
        if not self.authenticated or device != self.authenticated_device:
            self.notify("ERR:AUTH_REQUIRED")
            return
        self.bridge.link_activity()
        if command.kind == CommandKind.HEARTBEAT:
            return
        if command.kind == CommandKind.HANDSHAKE:
            self.notify("mode:M_default")
            self._send_snapshot()
            return
        if command.kind == CommandKind.STICK:
            self.bridge.update_stick(command.payload)
            return
        if command.kind == CommandKind.ACTION:
            self.bridge.pulse(command.payload)
            self.notify("ACK:" + command.wire)
            self._play_action(command.payload)
            return
        if command.kind == CommandKind.GAIT:
            if self.bridge.request_gait(command.payload):
                self.notify(command.wire)
                self.audio.play("gait_on" if command.payload == "RUN" else "gait_off")
            else:
                self.notify("ERR:" + command.wire + ":STATE")
            return
        if command.kind == CommandKind.SOUND:
            enabled = command.payload == "ON"
            self.audio.set_prompts(enabled)
            self.notify(f"sound {command.payload}")
            return
        if command.kind == CommandKind.VOLUME:
            threading.Thread(
                target=self._set_volume,
                args=(int(command.payload), command.wire),
                name="quadruped-ble-volume",
                daemon=True,
            ).start()
            return
        if command.kind == CommandKind.WIFI:
            self.audio.play("wifi_changed")
            ssid, password = command.payload.split("\x1e", 1)
            threading.Thread(
                target=self._connect_wifi,
                args=(ssid, password),
                name="quadruped-ble-wifi",
                daemon=True,
            ).start()
            return
        if command.kind == CommandKind.RENAME:
            save_device_name(self.name_file, command.payload)
            self.notify(command.wire)
            self.notify("INFO:RESTART_REQUIRED")
            return
        self.notify("ERR:UNSUPPORTED:" + command.wire)

    def _play_action(self, action: str) -> None:
        if action == "stand":
            self.audio.play("stand")
        elif action == "sit":
            self.audio.play("sit")

    def _connect_wifi(self, ssid: str, password: str) -> None:
        try:
            ok, reason = connect_wifi(ssid, password)
        except (FileNotFoundError, OSError, subprocess.SubprocessError) as error:
            ok, reason = False, type(error).__name__
        if ok:
            self.notify("WIFI OK")
            self.audio.play("wifi_connected")
            ip = local_ip()
            if ip:
                self.notify("IP:" + ip)
        else:
            self.notify("WIFI FAIL " + reason)
            self.audio.play("wifi_disconnected")

    def _set_volume(self, percent: int, wire: str) -> None:
        if self.audio.set_volume(percent):
            self.notify("ACK:" + wire)
        else:
            self.notify("ERR:" + wire + ":AUDIO")

    def _status_changed(self, status, force: bool = False) -> None:
        self.deployment_available = True
        if not self.authenticated:
            return
        wires = {
            "state": "state:" + status.state_name,
            "fsm": "fsm:" + str(status.state),
            "gait": "GAIT " + ("ON" if status.state_name == "RUN" else "OFF"),
            "motor": "mp:" + ("ON" if status.state_name not in ("IDLE", "FAULT_STOP") else "OFF"),
            "health": "health:motor={}:imu={}:input={}:actuation={}".format(
                int(status.motor_feedback_healthy),
                int(status.imu_healthy),
                int(status.joystick_fresh),
                int(status.actuation_permitted),
            ),
        }
        for key, wire in wires.items():
            if force or key not in self.last_status_wires or self.last_status_wires[key] != wire:
                self.notify(wire)
                self.last_status_wires[key] = wire

    def _send_snapshot(self) -> None:
        status = self.bridge.status_snapshot()
        if status is not None:
            self._status_changed(status, force=True)
        else:
            self.deployment_available = False
            self.notify("state:UNAVAILABLE")
        ip = local_ip()
        if ip:
            self.notify("IP:" + ip)

    def _link_timeout(self, reason: str) -> None:
        self.authenticated = False
        self.authenticated_device = ""
        self.notify("ERR:" + reason)
        self.audio.play("ble_disconnected")

    def _status_watchdog(self) -> bool:
        if self.authenticated and self.bridge.status_snapshot() is None and self.deployment_available:
            self.deployment_available = False
            self.notify("state:UNAVAILABLE")
            self.notify("health:motor=0:imu=0:input=0:actuation=0")
        return True

    def _on_device_properties(self, interface, changed, _invalidated, path="") -> None:
        if interface != DEVICE or not str(path).startswith(self.adapter_path):
            return
        if "Connected" not in changed:
            return
        if bool(changed["Connected"]):
            self.connected_paths.add(str(path))
        else:
            self.connected_paths.discard(str(path))
            if not self.connected_paths:
                self.notify_active = False
                self.authenticated = False
                self.authenticated_device = ""
                self.bridge.link_disconnected()
                self.audio.play("ble_disconnected")
            elif str(path) == self.authenticated_device:
                self.authenticated = False
                self.authenticated_device = ""
                self.bridge.link_disconnected()
                self.audio.play("ble_disconnected")

    def _find_adapter(self) -> str:
        manager = dbus.Interface(self.bus.get_object(BLUEZ, "/"), OBJECT_MANAGER)
        for path, interfaces in manager.GetManagedObjects().items():
            if GATT_MANAGER in interfaces and ADV_MANAGER in interfaces:
                if str(path).endswith("/" + self.adapter_name):
                    return str(path)
        raise RuntimeError(f"Bluetooth adapter {self.adapter_name} does not support GATT advertising")

    def run(self) -> None:
        """注册 GATT 和广播并进入 GLib 主循环。

        :return: None。
        """
        self.adapter_path = self._find_adapter()
        self.pairing_agent = PairingAgent(self.bus)
        agent_manager = dbus.Interface(self.bus.get_object(BLUEZ, "/org/bluez"), AGENT_MANAGER)
        agent_manager.RegisterAgent(self.pairing_agent.get_path(), "NoInputNoOutput")
        agent_manager.RequestDefaultAgent(self.pairing_agent.get_path())
        properties = dbus.Interface(self.bus.get_object(BLUEZ, self.adapter_path), PROPERTIES)
        properties.Set(ADAPTER, "Powered", dbus.Boolean(True))
        properties.Set(ADAPTER, "Alias", self.name)
        properties.Set(ADAPTER, "Pairable", dbus.Boolean(True))
        properties.Set(ADAPTER, "PairableTimeout", dbus.UInt32(0))
        self.bus.add_signal_receiver(
            self._on_device_properties,
            dbus_interface=PROPERTIES,
            signal_name="PropertiesChanged",
            path_keyword="path",
        )

        self.application = Application(self.bus)
        self.service = Service(self.bus)
        self.write_characteristic = Characteristic(
            self.bus,
            0,
            WRITE_UUID,
            ["write", "write-without-response", "encrypt-write"],
            self.service,
            self._on_write,
        )
        self.notify_characteristic = Characteristic(
            self.bus,
            1,
            NOTIFY_UUID,
            ["read", "notify", "encrypt-read"],
            self.service,
            notify_handler=self._on_notify,
        )
        self.service.characteristics.extend([self.write_characteristic, self.notify_characteristic])
        self.application.services.append(self.service)
        self.advertisement = Advertisement(self.bus, self.name)

        gatt_manager = dbus.Interface(self.bus.get_object(BLUEZ, self.adapter_path), GATT_MANAGER)
        advertising_manager = dbus.Interface(self.bus.get_object(BLUEZ, self.adapter_path), ADV_MANAGER)
        gatt_manager.RegisterApplication(self.application.get_path(), dbus.Dictionary({}, signature="sv"))
        advertising_manager.RegisterAdvertisement(
            self.advertisement.get_path(), dbus.Dictionary({}, signature="sv")
        )
        self.audio.play("ble_ready")
        GLib.timeout_add(250, self._status_watchdog)
        self.mainloop.run()

    def stop(self) -> None:
        """停止 GATT 主循环和音频线程。

        :return: None。
        """
        self.bridge.link_disconnected()
        self.audio.stop()
        if self.mainloop.is_running():
            self.mainloop.quit()


def local_ip() -> str:
    """返回当前非回环 IPv4 地址。

    :return: IPv4 地址；无法确定时返回空字符串。
    """
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.connect(("192.168.255.255", 1))
        return sock.getsockname()[0]
    except OSError:
        return ""
    finally:
        sock.close()


def main() -> int:
    """启动 ROS 2 Humble 与 BlueZ GATT 服务。

    :return: 进程退出码。
    """
    dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
    rclpy.init()
    bridge, executor, ros_thread = start_ros_bridge()
    server = GattServer(bridge)
    try:
        server.run()
    except KeyboardInterrupt:
        pass
    finally:
        server.stop()
        executor.shutdown()
        bridge.destroy_node()
        rclpy.shutdown()
        ros_thread.join(timeout=2.0)
    return 0
