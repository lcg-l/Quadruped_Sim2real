#!/usr/bin/env python3
"""验证模式切换、实体按键等价、扳机量程和断流处理，不连接电机。"""
import copy
from collections import deque
import importlib.util
import json
from pathlib import Path
import struct
import tempfile
import unittest
from unittest import mock

SPEC = importlib.util.spec_from_file_location(
    'joystick_adapter', Path(__file__).resolve().parents[1] / 'scripts/joystick_adapter.py')
adapter = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(adapter)


class FakeDevice:
    def __init__(self, mode='bfm'):
        self.name = 'BEITONG BEITONG A2P3A BFM DONGLE' if mode == 'bfm' else 'Microsoft X-Box 360 pad'
        self.identity = [3, 0x20bc, 0x511c, 0x111] if mode == 'bfm' else [3, 0x45e, 0x28e, 0x114]
        self.axis_codes = [0, 1, 2, 5, 9, 10, 16, 17] if mode == 'bfm' else [0, 1, 2, 3, 4, 5, 16, 17]
        self.key_codes = list(range(304, 319)) + [398] if mode == 'bfm' else list(adapter.BUTTONS.values())
        self.ranges = {c: [0, 255] for c in self.axis_codes}
        self.ranges.update({16: [-1, 1], 17: [-1, 1]})
        self.axes = {c: 127.5 if c < 16 else 0 for c in self.axis_codes}
        for code in ((9, 10) if mode == 'bfm' else (2, 5)):
            self.axes[code] = 0
        self.keys = set()

    signature = adapter.InputDevice.signature


class JoystickAdapterTest(unittest.TestCase):
    def test_saved_ros1_stick_buttons_are_migrated(self):
        device = FakeDevice()
        profile = copy.deepcopy(adapter.select_profile(device, {}))
        profile['buttons']['L'] = profile['buttons'].pop('l')
        profile['buttons']['R'] = profile['buttons'].pop('r')
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'profiles.json'
            path.write_text(json.dumps({device.signature(): profile}))
            loaded = adapter.select_profile(device, adapter.load_profiles(path))
        self.assertEqual(loaded['buttons']['l'], 317)
        self.assertEqual(loaded['buttons']['r'], 318)

    def test_all_physical_buttons_are_equivalent_despite_different_indices(self):
        # BFM 的 X 在编号 3，XInput 的 X 在编号 2；按键码映射保持实体含义相同。
        a, b = FakeDevice(), FakeDevice('xinput')
        self.assertNotEqual(a.key_codes.index(307), b.key_codes.index(307))
        for field, code in adapter.BUTTONS.items():
            a.keys = b.keys = {code}
            left = adapter.normalize(a, adapter.select_profile(a, {}))
            right = adapter.normalize(b, adapter.select_profile(b, {}))
            self.assertEqual(left, right, field)
            self.assertEqual(left[field], 1)
            self.assertEqual(sum(left[k] for k in adapter.BUTTONS), 1)

    def test_combinations_for_stand_sit_run_and_four_flips(self):
        for field in ('start', 'rb', 'lb', 'y', 'x', 'b', 'a'):
            outputs = []
            for mode in ('bfm', 'xinput'):
                d = FakeDevice(mode)
                p = adapter.select_profile(d, {})
                d.keys = {p['buttons'][field]}
                for trigger in adapter.TRIGGERS:
                    d.axes[p['axes'][trigger]['code']] = p['axes'][trigger]['full']
                outputs.append(adapter.normalize(d, p))
            self.assertEqual(outputs[0], outputs[1])
            self.assertEqual((outputs[0]['lt'], outputs[0]['rt'], outputs[0][field]), (1, 1, 1))

    def test_sticks_and_dpad_have_same_direction(self):
        for field in adapter.STICKS + adapter.DPAD:
            for sign in (-1, 1):
                outputs = []
                for mode in ('bfm', 'xinput'):
                    d = FakeDevice(mode)
                    p = adapter.select_profile(d, {})
                    s = p['axes'][field]
                    d.axes[s['code']] = d.ranges[s['code']][0 if sign == 1 else 1]
                    outputs.append(adapter.normalize(d, p))
                self.assertEqual(outputs[0], outputs[1])
                self.assertEqual(outputs[0][field], sign)

    def test_trigger_release_half_and_full_use_device_range(self):
        for mode in ('bfm', 'xinput'):
            for low, high in [(0, 255), (-32768, 32767), (0, 1023)]:
                d = FakeDevice(mode)
                codes = (9, 10) if mode == 'bfm' else (2, 5)
                for code in codes:
                    d.ranges[code] = [low, high]
                p = adapter.select_profile(d, {})
                for fraction in (0, 0.25, 0.5, 0.75, 1):
                    for code in codes:
                        d.axes[code] = low + fraction * (high - low)
                    out = adapter.normalize(d, p)
                    self.assertEqual(out['lt'], fraction)
                    self.assertEqual(out['rt'], fraction)

    def test_released_triggers_do_not_enable_modes(self):
        for mode in ('bfm', 'xinput'):
            d = FakeDevice(mode)
            d.keys = {315}
            out = adapter.normalize(d, adapter.select_profile(d, {}))
            self.assertEqual((out['lt'], out['rt'], out['start']), (0, 0, 1))

    def test_stop_buttons_do_not_require_triggers(self):
        for mode in ('bfm', 'xinput'):
            d = FakeDevice(mode)
            p = adapter.select_profile(d, {})
            for field in ('center', 'back', 'r'):
                d.keys = {p['buttons'][field]}
                self.assertEqual(adapter.normalize(d, p)[field], 1)

    def test_mode_switch_selects_new_profile_and_no_old_buttons(self):
        first = FakeDevice()
        first.keys = {315}
        second = FakeDevice('xinput')
        p1, p2 = adapter.select_profile(first, {}), adapter.select_profile(second, {})
        self.assertNotEqual(p1['axes']['lt']['code'], p2['axes']['lt']['code'])
        self.assertEqual(adapter.normalize(second, p2)['start'], 0)
        self.assertNotEqual(first.signature(), second.signature())

    def test_unknown_layout_is_not_guessed(self):
        d = FakeDevice()
        d.identity[1] = 0x1234
        with self.assertRaises(ValueError):
            adapter.select_profile(d, {})

    def test_saved_profile_handles_other_mode_and_reversed_trigger(self):
        d = FakeDevice()
        p = adapter.select_profile(d, {})
        d.identity = [5, 123, 456, 789]
        d.name = '另一种模式'
        p['axes']['lt'].update(rest=255, full=0)
        selected = adapter.select_profile(d, {d.signature(): p})
        d.axes[9] = 255
        self.assertEqual(adapter.normalize(d, selected)['lt'], 0)
        d.axes[9] = 0
        self.assertEqual(adapter.normalize(d, selected)['lt'], 1)

    def test_profile_validation_rejects_missing_or_aliased_controls(self):
        d = FakeDevice()
        p = adapter.select_profile(d, {})
        for mutation in (lambda p: p['buttons'].update(start=999),
                         lambda p: p['buttons'].update(start=304),
                         lambda p: p['axes']['lt'].update(full=0),
                         lambda p: p['axes']['lt'].update(full=float('nan')),
                         lambda p: p['axes']['lt'].update(code=0)):
            invalid = copy.deepcopy(p)
            mutation(invalid)
            with self.assertRaises(ValueError):
                adapter.validate_profile(d, invalid)

    def test_signature_ignores_current_input_and_device_number(self):
        d = FakeDevice()
        before = d.signature()
        d.axes[0] = 255
        d.keys = {304}
        d.path = '/dev/input/event99'
        self.assertEqual(before, d.signature())

    def test_quantized_center_uses_deadzone(self):
        d = FakeDevice()
        d.axes[0] = 128
        self.assertEqual(adapter.normalize(d, adapter.select_profile(d, {}), 0.01)['l_horizontal'], 0)

    def test_evdev_packet_decode_and_disconnect(self):
        d = object.__new__(adapter.InputDevice)
        d.fd = 77
        d.pending = deque()
        d.axes = {0: 128}
        d.keys = set()
        d.dropped = False
        data = b''.join(adapter.EVENT.pack(0, 0, *e) for e in [(3, 0, 0), (1, 315, 1), (0, 0, 0)])
        with mock.patch.object(adapter.select, 'select', return_value=([77], [], [])), mock.patch.object(adapter.os, 'read', return_value=data):
            self.assertTrue(d.read())
            self.assertEqual(d.keys, {315})
            self.assertEqual(d.axes[0], 0)
        with mock.patch.object(adapter.select, 'select', return_value=([77], [], [])), mock.patch.object(adapter.os, 'read', return_value=b''):
            with self.assertRaises(OSError):
                d.read()

    def test_syn_dropped_does_not_publish_partial_state(self):
        d = object.__new__(adapter.InputDevice)
        d.fd, d.axes, d.keys, d.dropped = 77, {0: 128}, set(), False
        d.pending = deque()
        with mock.patch.object(adapter.select, 'select', return_value=([77], [], [])), mock.patch.object(adapter.os, 'read', return_value=adapter.EVENT.pack(0, 0, 0, 3, 0)):
            self.assertFalse(d.read())
            self.assertTrue(d.dropped)
        with mock.patch.object(adapter.select, 'select', return_value=([77], [], [])), mock.patch.object(adapter.os, 'read', return_value=adapter.EVENT.pack(0, 0, 0, 0, 0)), mock.patch.object(d, 'sync') as sync:
            self.assertTrue(d.read())
            sync.assert_called_once()
            self.assertFalse(d.dropped)

    def test_fast_press_release_in_one_read_keeps_both_edges(self):
        d = object.__new__(adapter.InputDevice)
        d.fd, d.axes, d.keys, d.dropped = 77, {}, set(), False
        d.pending = deque()
        events = [(1, 310, 1), (0, 0, 0), (1, 310, 0), (0, 0, 0)]
        data = b''.join(adapter.EVENT.pack(0, 0, *e) for e in events)
        with mock.patch.object(adapter.select, 'select', return_value=([77], [], [])), mock.patch.object(adapter.os, 'read', return_value=data) as read:
            self.assertTrue(d.read())
            self.assertEqual(d.keys, {310})
            self.assertTrue(d.read())
            self.assertEqual(d.keys, set())
            read.assert_called_once()

    def test_trigger_threshold_crossing_is_an_immediate_event(self):
        d = FakeDevice()
        p = adapter.select_profile(d, {})
        rest = adapter.discrete_state(adapter.normalize(d, p))
        d.axes[9] = 200
        self.assertNotEqual(rest, adapter.discrete_state(adapter.normalize(d, p)))


if __name__ == '__main__':
    unittest.main()
