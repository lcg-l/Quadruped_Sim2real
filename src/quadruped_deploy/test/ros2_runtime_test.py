"""Exercise installed ROS 2 APIs with synthetic input; never open robot hardware."""
import math
import os
from pathlib import Path
import pty
import signal
import struct
import subprocess
import sys
import time

import pytest
import yaml
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from ament_index_python.packages import get_package_prefix
from sensor_msgs.msg import Imu
from sim2real_msg.msg import Joy
from yesense_imu.msg import YesenseImuSensorData

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from quadruped_deploy_launch.config import load_parameters

ROOT = Path(__file__).resolve().parents[3]


@pytest.fixture
def ros_node(monkeypatch):
    # Each CTest process has a separate DDS domain, isolated from a running robot.
    monkeypatch.setenv('ROS_DOMAIN_ID', str(50 + os.getpid() % 150))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    context = Context()
    rclpy.init(args=[], context=context)
    node = rclpy.create_node('migration_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    yield node
    executor.shutdown()
    node.destroy_node()
    context.shutdown()


def executable(package, name):
    return str(Path(get_package_prefix(package)) / 'lib' / package / name)


def stop_process(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
    try:
        output, _ = process.communicate(timeout=8)
    except subprocess.TimeoutExpired:
        process.kill()  # Synthetic test subprocess only; never used by hardware scripts.
        output, _ = process.communicate()
        pytest.fail('Synthetic node did not stop on SIGINT: ' + output)
    return output


def packet(sequence):
    payload = (b'\x10\x0c' + struct.pack('<iii', 1000000, 2000000, 3000000)
               + b'\x20\x0c' + struct.pack('<iii', 1000000, 2000000, 3000000)
               + b'\x41\x10' + struct.pack('<iiii', 1000000, 0, 0, 0))
    content = struct.pack('<HB', sequence, len(payload)) + payload
    a = b = 0
    for byte in content:
        a = (a + byte) & 255
        b = (b + a) & 255
    return b'YS' + content + bytes([a, b])


def test_imu_pty_publication_transform_and_shutdown(ros_node):
    master, slave = pty.openpty()
    samples, raw = [], []
    ros_node.create_subscription(Imu, '/imu/data', samples.append, qos_profile_sensor_data)
    ros_node.create_subscription(YesenseImuSensorData, '/yesense/sensor_data', raw.append, 10)
    process = subprocess.Popen([
        executable('yesense_imu', 'yesense_imu_node'), '--ros-args',
        '-p', 'yesense_port:=' + os.ttyname(slave), '-p', 'yesense_baudrate:=115200'],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        end = time.monotonic() + 12
        sequence = 1
        while time.monotonic() < end and (not samples or not raw):
            os.write(master, packet(sequence))
            sequence += 1
            ros_node.executor.spin_once(timeout_sec=0.05)
            assert process.poll() is None, 'IMU node exited before delivering a sample'
        assert samples and raw, 'No IMU DDS samples received from the PTY protocol stream'
        msg = samples[-1]
        assert msg.header.frame_id == 'base_link'
        assert msg.header.stamp.sec > 0
        assert msg.linear_acceleration.x == pytest.approx(1.0, abs=1e-5)
        assert msg.linear_acceleration.y == pytest.approx(-3.0, abs=1e-5)
        assert msg.linear_acceleration.z == pytest.approx(2.0, abs=1e-5)
        assert msg.orientation.x == pytest.approx(-math.sqrt(0.5), abs=1e-5)
        assert msg.orientation.w == pytest.approx(math.sqrt(0.5), abs=1e-5)
        assert raw[-1].accel.linear.y == pytest.approx(2.0, abs=1e-5)
        assert raw[-1].quaternion.q0 == pytest.approx(1.0, abs=1e-5)
    finally:
        output = stop_process(process)
        os.close(master)
        os.close(slave)
    assert process.returncode == 0, output


def test_joystick_ros2_fields_and_qos(ros_node):
    received = []
    ros_node.create_subscription(Joy, '/joy_msg', received.append, 32)
    adapter = Path(__file__).resolve().parents[1] / 'scripts' / 'joystick_adapter.py'
    # Substitute only the physical input source, retaining the production rclpy publisher.
    code = '''import importlib.util, time
spec = importlib.util.spec_from_file_location('adapter', ADAPTER_PATH)
adapter = importlib.util.module_from_spec(spec)
spec.loader.exec_module(adapter)
class Device:
    name = 'synthetic input'
    path = '/synthetic'
    dropped = False
    axes = {c: 0 for c in range(8)}
    ranges = {c: [-1, 1] for c in range(8)}
    axis_codes = list(range(8))
    key_codes = list(adapter.BUTTONS.values())
    keys = {318}
    def read(self, timeout): time.sleep(timeout)
    def signature(self): return 'synthetic'
    def close(self): pass
profile = {'name': 'synthetic', 'buttons': adapter.BUTTONS, 'axes': {
    f: {'code': i, 'rest': 0, 'full': 1}
    for i, f in enumerate(adapter.STICKS + adapter.TRIGGERS + adapter.DPAD)}}
adapter.find_device = lambda *_: (Device(), profile)
adapter.ros_main()
'''.replace('ADAPTER_PATH', repr(str(adapter)))
    process = subprocess.Popen([sys.executable, '-c', code], stdout=subprocess.PIPE,
                               stderr=subprocess.STDOUT, text=True)
    try:
        end = time.monotonic() + 10
        while not received and time.monotonic() < end:
            ros_node.executor.spin_once(timeout_sec=0.1)
            assert process.poll() is None, 'Joystick node exited before delivering a sample'
        assert received
        assert received[-1].r == 1.0
        assert received[-1].l == 0.0
        assert received[-1].rt == received[-1].lt == 0.0
    finally:
        output = stop_process(process)
    assert process.returncode == 0, output


def test_missing_hardware_fails_closed_with_real_configuration(ros_node, tmp_path):
    params = load_parameters(ROOT / 'config/devices.yaml', ROOT / 'config/hardware.yaml',
                             ROOT / 'robot/ri_4530/hardware/config.yaml',
                             ROOT / 'robot/ri_4530/software/config.yaml',
                             ROOT / 'config/joy.yaml')
    params['robot.Serial_Ports.ports'] = [f'/dev/serial/by-id/ROS2_SMOKE_MISSING_{i}' for i in range(4)]
    bundle = ROOT / 'robot/ri_4530/policy/locomotion'
    params.update(policy_name='himloco', policy_config_path=str(bundle / 'config.yaml'),
                  policy_model_path=str(bundle / 'policy.rknn'),
                  policy_name='himloco', policy_config_path=str(bundle / 'config.yaml'),
                  policy_model_path=str(bundle / 'policy.rknn'))
    path = tmp_path / 'params.yaml'
    path.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
    binary = os.environ.get('QUADRUPED_DEPLOY_EXECUTABLE') or executable('quadruped_deploy', 'quadruped_deploy_node')
    result = subprocess.run([binary, '--ros-args', '--params-file', str(path)],
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=10)
    assert result.returncode == 1, result.stdout
    assert 'topology is not initialized' in result.stdout, result.stdout
    assert 'parameter validation failed' not in result.stdout, result.stdout


def test_imu_missing_port_stops_on_sigint(ros_node):
    process = subprocess.Popen([
        executable('yesense_imu', 'yesense_imu_node'), '--ros-args',
        '-p', 'yesense_port:=/dev/ROS2_SMOKE_MISSING_IMU'],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    time.sleep(0.5)
    output = stop_process(process)
    assert process.returncode == 0, output
