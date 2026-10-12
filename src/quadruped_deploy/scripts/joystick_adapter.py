#!/usr/bin/env python3
"""按设备布局统一手柄输入；直接读取 Linux 输入事件，支持重连和独立校准。"""
import argparse
from collections import deque
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import select
import struct
import time

EVENT = struct.Struct('@llHHi')
BUTTONS = dict(a=304, b=305, x=307, y=308, lb=310, rb=311,
               back=314, start=315, center=316, l=317, r=318)
STICKS = ('l_horizontal', 'l_vertical', 'r_horizontal', 'r_vertical')
TRIGGERS = ('lt', 'rt')
DPAD = ('dpad_horizontal', 'dpad_vertical')
PROFILE_PATH = '~/.config/sim2real/joystick_profiles.json'


def ioctl_read(fd, number, size):
    return fcntl.ioctl(fd, 0x80000000 | (size << 16) | (ord('E') << 8) | number,
                       bytes(size))


def bits(data):
    return [i for i in range(len(data) * 8) if data[i // 8] & (1 << (i % 8))]


class InputDevice:
    """只读输入设备；不独占设备，也不向电机或手柄写入命令。"""
    def __init__(self, path):
        path = Path(path).resolve()
        if path.name.startswith('js'):
            events = sorted((Path('/sys/class/input') / path.name / 'device').glob('event*'))
            if len(events) != 1:
                raise OSError('无法找到手柄对应的 event 设备: ' + str(path))
            path = Path('/dev/input') / events[0].name
        self.path = str(path)
        self.fd = os.open(self.path, os.O_RDONLY | os.O_NONBLOCK)
        try:
            self.name = ioctl_read(self.fd, 0x06, 256).split(b'\0')[0].decode(errors='replace')
            self.identity = list(struct.unpack('4H', ioctl_read(self.fd, 0x02, 8)))
            self.axis_codes = bits(ioctl_read(self.fd, 0x23, 8))
            self.key_codes = bits(ioctl_read(self.fd, 0x21, 96))
            self.axes = {}
            self.ranges = {}
            self.keys = set()
            self.dropped = False
            self.pending = deque()
            self.sync()
        except Exception:
            self.close()
            raise

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None

    def signature(self):
        # 不包含 event/js 编号，拔插和 USB/蓝牙设备重排不改变同一布局的标识。
        content = [self.identity, self.name, self.axis_codes, self.key_codes,
                   sorted(self.ranges.items())]
        return hashlib.sha256(json.dumps(content, sort_keys=True).encode()).hexdigest()[:24]

    def sync(self):
        for code in self.axis_codes:
            value, low, high, _, _, _ = struct.unpack('6i', ioctl_read(self.fd, 0x40 + code, 24))
            self.axes[code] = value
            self.ranges[code] = [low, high]
        self.keys = set(bits(ioctl_read(self.fd, 0x18, 96)))

    def read(self, timeout=0.01):
        if not self.pending:
            if not select.select([self.fd], [], [], timeout)[0]:
                return False
            data = os.read(self.fd, EVENT.size * 64)
            if not data or len(data) % EVENT.size:
                raise OSError('手柄连接中断或输入事件不完整')
            self.pending.extend(EVENT.iter_unpack(data))
        while self.pending:
            _, _, kind, code, value = self.pending.popleft()
            if kind == 0 and code == 3:  # SYN_DROPPED 后等待同步边界，再重新读取完整状态。
                self.dropped = True
            elif kind == 0 and code == 0:
                if self.dropped:
                    self.pending.clear()
                    self.sync()
                    self.dropped = False
                # 一次只交付一帧，避免同次读取中的按下和松开相互覆盖。
                return True
            elif not self.dropped:
                if kind == 3:
                    self.axes[code] = value
                elif kind == 1:
                    if value:
                        self.keys.add(code)
                    else:
                        self.keys.discard(code)
        return False


def load_profiles(path):
    path = Path(path).expanduser()
    if not path.exists():
        return {}
    data = json.loads(path.read_text())
    if not isinstance(data, dict):
        raise ValueError('手柄校准文件必须是 JSON 对象')
    for profile in data.values():
        for old, new in [('L', 'l'), ('R', 'r')]:
            if old in profile.get('buttons', {}):
                profile['buttons'][new] = profile['buttons'].pop(old)
    return data


def validate_profile(device, profile):
    if set(profile['buttons']) != set(BUTTONS) or set(profile['axes']) != set(STICKS + TRIGGERS + DPAD):
        raise ValueError('校准文件的控件列表不完整或包含未知字段')
    for field in BUTTONS:
        code = profile['buttons'][field]
        if not isinstance(code, int) or code not in device.key_codes:
            raise ValueError('缺少按键: ' + field)
    if len(set(profile['buttons'].values())) != len(BUTTONS):
        raise ValueError('不同实体按键不能使用同一编号')
    for field in STICKS + TRIGGERS + DPAD:
        spec = profile['axes'][field]
        if spec['code'] not in device.axis_codes:
            raise ValueError('缺少轴: ' + field)
        low, high = device.ranges[spec['code']]
        rest, full = spec['rest'], spec['full']
        if not all(math.isfinite(x) for x in (rest, full)) or rest == full:
            raise ValueError('无效轴校准: ' + field)
        if not low <= rest <= high or not low <= full <= high:
            raise ValueError('校准值超出设备轴范围: ' + field)
    if len({profile['axes'][f]['code'] for f in STICKS + TRIGGERS + DPAD}) != 8:
        raise ValueError('摇杆、扳机和十字键需要独立输入轴')
    return profile


def select_profile(device, saved):
    signature = device.signature()
    if signature in saved:
        return validate_profile(device, saved[signature])
    vendor, product = device.identity[1:3]
    codes = set(device.axis_codes)
    # BFM 使用 Z/RZ 表示右摇杆、GAS/BRAKE 表示扳机；按 HID 按键码映射，跳过 C/Z 等空位。
    if vendor == 0x20bc and 'BFM' in device.name.upper() and {0, 1, 2, 5, 9, 10, 16, 17} <= codes:
        name = '北通 BFM / DInput'
        right, triggers = (2, 5), (9, 10)
    # xpad 标准布局。使用真实 ABS 范围，兼容固件量程差异和 js 校准设置。
    elif ((vendor, product) == (0x045e, 0x028e) or 'X-BOX' in device.name.upper()) and {0, 1, 2, 3, 4, 5, 16, 17} <= codes:
        name = 'XInput'
        right, triggers = (3, 4), (2, 5)
    else:
        raise ValueError('未识别的布局，请运行 joystick_adapter.py --calibrate；校准后自动识别')
    axes = {}
    for field, code in zip(STICKS + TRIGGERS + DPAD,
                           (0, 1) + right + triggers + (16, 17)):
        low, high = device.ranges[code]
        axes[field] = {'code': code, 'rest': low if field in TRIGGERS else (low + high) / 2,
                       'full': high if field in TRIGGERS else low}
    return validate_profile(device, {'name': name, 'buttons': dict(BUTTONS), 'axes': axes})


def normalize(device, profile, deadzone=0.001):
    result = {field: float(code in device.keys) for field, code in profile['buttons'].items()}
    for field, spec in profile['axes'].items():
        value = (device.axes[spec['code']] - spec['rest']) / (spec['full'] - spec['rest'])
        if field in TRIGGERS:
            value = max(0.0, min(1.0, value))
        else:
            # 保留左右两侧完整行程；校准中记录的 full 对应正方向。
            if value < 0:
                low, high = device.ranges[spec['code']]
                opposite = high if spec['full'] < spec['rest'] else low
                value = -(device.axes[spec['code']] - spec['rest']) / (opposite - spec['rest'])
            value = max(-1.0, min(1.0, value))
            value = 0.0 if abs(value) <= deadzone else value
        result[field] = value
    return result


def find_device(configured, profiles):
    # 优先使用配置设备；若模式切换改变 js 编号，再扫描已识别的候选设备。
    candidates = [configured] + [str(p) for p in sorted(Path('/dev/input').glob('js*'))]
    errors = []
    for path in dict.fromkeys(candidates):
        device = None
        try:
            device = InputDevice(path)
            profile = select_profile(device, profiles)
            return device, profile
        except (OSError, ValueError, KeyError, TypeError) as exc:
            errors.append('%s: %s' % (path, exc))
            if device:
                device.close()
    raise OSError('; '.join(errors))


def calibrate(device, path):
    """逐个确认实体控件，仅保存输入映射，不发布 ROS 消息。"""
    import subprocess
    # comm 在 Linux 上会截断，另查完整命令，避免校准过程中机器人同时接收按键。
    processes = subprocess.run(['pgrep', '-f', '[/]quadruped_deploy_node'], stdout=subprocess.PIPE)
    if processes.returncode == 0:
        raise ValueError('请先停止机器人部署进程，再校准手柄')
    profile = {'name': device.name + '（实体按键校准）', 'buttons': {}, 'axes': {}}
    print('校准只读取手柄。每次按提示操作，然后在终端按回车。')
    for field, label in [('a', 'A'), ('b', 'B'), ('x', 'X'), ('y', 'Y'), ('lb', 'LB'), ('rb', 'RB'),
                         ('back', 'Back'), ('start', 'Start'), ('center', 'Home'),
                         ('l', '左摇杆点击'), ('r', '右摇杆点击')]:
        input('仅按住 %s，然后回车：' % label)
        device.sync()
        pressed = device.keys & set(device.key_codes)
        if len(pressed) != 1:
            raise ValueError('需要且只能按住一个按键，当前编号: ' + str(sorted(pressed)))
        profile['buttons'][field] = pressed.pop()
    input('松开全部按键、扳机和摇杆，然后回车：')
    device.sync()
    neutral = dict(device.axes)
    labels = ('左摇杆向左', '左摇杆向前', '右摇杆向左', '右摇杆向前',
              '左扳机 LT 按到底', '右扳机 RT 按到底', '十字键向左', '十字键向上')
    for field, label in zip(STICKS + TRIGGERS + DPAD, labels):
        input('仅操作【%s】并保持，然后回车：' % label)
        device.sync()
        moved = [code for code in device.axis_codes
                 if device.ranges[code][1] > device.ranges[code][0] and
                 abs(device.axes[code] - neutral[code]) / (device.ranges[code][1] - device.ranges[code][0]) > 0.35]
        if len(moved) != 1:
            raise ValueError('需要且只能移动一个轴，当前编号: ' + str(moved))
        code = moved[0]
        profile['axes'][field] = {'code': code, 'rest': neutral[code], 'full': device.axes[code]}
    validate_profile(device, profile)
    path = Path(path).expanduser()
    saved = load_profiles(path)
    saved[device.signature()] = profile
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(saved, ensure_ascii=False, indent=2) + '\n')
    os.replace(str(temporary), str(path))
    print('已保存，重连后自动使用: ' + str(path))


def discrete_state(values):
    return tuple(values[k] > 0.5 for k in tuple(BUTTONS) + TRIGGERS)


def ros_main():
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from rcl_interfaces.msg import ParameterDescriptor
    from sensor_msgs.msg import Joy as RawJoy
    from sim2real_msg.msg import Joy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import String
    rclpy.init()
    node = Node('joy_teleop')
    def param(name, default):
        return node.declare_parameter(name, default, ParameterDescriptor(read_only=True)).value
    configured = param('dev', '/dev/input/js0')
    profile_path = param('profiles_path', PROFILE_PATH)
    deadzone = float(param('deadzone', 0.001))
    period = 1.0 / max(10.0, float(param('autorepeat_rate', 50.0)))
    if not 0 <= deadzone < 1:
        raise ValueError('deadzone 必须在 [0, 1) 范围内')
    raw_pub = node.create_publisher(RawJoy, '/joy', 1)
    joy_pub = node.create_publisher(Joy, '/joy_msg', 32)
    velocity_pub = node.create_publisher(Twist, '/cmd_vel', 1)
    status_pub = node.create_publisher(String, '/joystick_mode', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    device = None
    next_publish = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            try:
                if device is None:
                    device, profile = find_device(configured, load_profiles(profile_path))
                    status = '%s | %s | %s | %s' % (profile['name'], device.name, device.path, device.signature())
                    node.get_logger().info('[Joystick] 已识别手柄模式: ' + status)
                    status_pub.publish(String(data=status))
                    next_publish = 0.0
                    previous_discrete = None
                device.read(min(period, 0.01))
                now = time.monotonic()
                if device.dropped:
                    continue
                values = normalize(device, profile, deadzone)
                current_discrete = discrete_state(values)
                if current_discrete == previous_discrete and now < next_publish:
                    continue
                previous_discrete = current_discrete
                joy_pub.publish(Joy(**values))
                velocity = Twist()
                velocity.linear.x = values['l_vertical']
                velocity.linear.y = values['l_horizontal'] * 0.75
                velocity.angular.z = values['r_horizontal'] * 0.75
                velocity_pub.publish(velocity)
                raw = RawJoy()
                raw.header.stamp = node.get_clock().now().to_msg()
                raw.header.frame_id = device.signature()
                raw.axes = [-(2 * device.axes[c] - sum(device.ranges[c])) /
                            max(1, device.ranges[c][1] - device.ranges[c][0]) for c in device.axis_codes]
                raw.buttons = [int(c in device.keys) for c in device.key_codes if c >= 0x100]
                raw_pub.publish(raw)
                next_publish = now + period
            except (OSError, ValueError, KeyError, TypeError) as exc:
                if device is not None:
                    device.close()
                    device = None
                status_pub.publish(String(data='手柄未连接或布局待校准: ' + str(exc)))
                node.get_logger().warning('[Joystick] ' + str(exc), throttle_duration_sec=3.0)
                # 不伪造持续的新鲜消息，部署节点按现有策略回到 SIT；重连后重新识别布局。
                time.sleep(0.3)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if device:
            device.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dev', default='/dev/input/js0')
    parser.add_argument('--profiles', default=PROFILE_PATH)
    parser.add_argument('--inspect', action='store_true', help='只读检查设备和统一输入')
    parser.add_argument('--calibrate', action='store_true', help='为当前模式逐个校准实体控件')
    parser.add_argument('--watch', type=float, default=0, metavar='SECONDS', help='只读监听统一输入')
    args, _ = parser.parse_known_args()
    if not (args.inspect or args.calibrate or args.watch):
        ros_main()
        return
    device = InputDevice(args.dev)
    try:
        if args.calibrate:
            calibrate(device, args.profiles)
            return
        print(json.dumps({'name': device.name, 'id': device.identity, 'signature': device.signature(),
                          'ranges': device.ranges, 'keys': device.key_codes}, ensure_ascii=False))
        profile = select_profile(device, load_profiles(args.profiles))
        print(json.dumps(profile, ensure_ascii=False))
        print(json.dumps(normalize(device, profile), ensure_ascii=False), flush=True)
        end = time.monotonic() + args.watch
        while time.monotonic() < end:
            if device.read(0.1):
                print(json.dumps(normalize(device, profile)), flush=True)
    finally:
        device.close()


if __name__ == '__main__':
    main()
