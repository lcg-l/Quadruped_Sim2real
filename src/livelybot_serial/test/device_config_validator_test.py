#!/usr/bin/env python3

import importlib.util
import pathlib
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[3]
MODULE_PATH = ROOT / "scripts" / "device_config_validator.py"
SPEC = importlib.util.spec_from_file_location("device_config_validator", MODULE_PATH)
VALIDATOR = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(VALIDATOR)


class DeviceConfigValidatorTest(unittest.TestCase):
    @staticmethod
    def document():
        return {
            "robot": {
                "Serial_Ports": [
                    {"serial_id": 3, "role": "RL", "port": "/dev/serial/by-id/rl"},
                    {"serial_id": 1, "role": "FL", "port": "/dev/serial/by-id/fl"},
                    {"serial_id": 4, "role": "RR", "port": "/dev/serial/by-path/rr"},
                    {"serial_id": 2, "role": "FR", "port": "/dev/serial/by-id/fr"},
                ]
            },
            "dev": "/dev/input/by-id/gamepad-joystick",
        }

    def test_serial_ids_define_order_and_joystick_is_persistent(self):
        resolver = lambda path, _label: "/resolved/" + pathlib.PurePath(path).name
        document = self.document()
        self.assertEqual(
            [
                "/dev/serial/by-id/fl",
                "/dev/serial/by-id/fr",
                "/dev/serial/by-id/rl",
                "/dev/serial/by-path/rr",
            ],
            VALIDATOR.validate_motor_ports(document, resolver),
        )
        self.assertEqual(
            "/dev/input/by-id/gamepad-joystick",
            VALIDATOR.validate_joystick(document, resolver),
        )

    def test_numbered_joystick_enumeration_is_rejected(self):
        document = self.document()
        document["dev"] = "/dev/input/js0"
        with self.assertRaises(VALIDATOR.DeviceConfigError):
            VALIDATOR.validate_joystick(document, lambda path, label: path)

    def test_placeholder_and_missing_devices_are_rejected(self):
        document = self.document()
        document["dev"] = "/dev/input/by-id/CONFIGURE_GAMEPAD-joystick"
        with self.assertRaises(VALIDATOR.DeviceConfigError):
            VALIDATOR.validate_joystick(document, lambda path, label: path)

        document = self.document()

        def missing(_path, label):
            raise VALIDATOR.DeviceConfigError(f"{label} does not exist")

        with self.assertRaises(VALIDATOR.DeviceConfigError):
            VALIDATOR.validate_motor_ports(document, missing)

    def test_duplicate_resolved_motor_target_is_rejected(self):
        document = self.document()
        with self.assertRaises(VALIDATOR.DeviceConfigError):
            VALIDATOR.validate_motor_ports(
                document, lambda _path, _label: "/dev/ttyACM0"
            )


if __name__ == "__main__":
    unittest.main()
