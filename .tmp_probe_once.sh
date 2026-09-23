#!/usr/bin/env bash
set -Eeuo pipefail
repo="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
tmp="$(mktemp -d /tmp/htdw-live-probe.XXXXXX)"
trap 'rm -rf -- "$tmp"' EXIT INT TERM
cp "$repo/policy/devices.yaml" "$tmp/devices.yaml"
cp "$repo/policy/htdw_4438_hardware.yaml" "$tmp/hardware.yaml"
python3 - "$tmp/devices.yaml" "$tmp/hardware.yaml" <<'PY'
from pathlib import Path
import sys
import yaml

devices_path = Path(sys.argv[1])
hardware_path = Path(sys.argv[2])
devices = yaml.safe_load(devices_path.read_text(encoding="utf-8"))
hardware = yaml.safe_load(hardware_path.read_text(encoding="utf-8"))
devices["robot"]["Serial_Type"] = ""
robot = hardware["robot"]
robot["Serial_Type"] = ""
robot["Serial_Ports"] = [
    {"serial_id": 1, "role": "FL", "port": "/dev/serial/by-id/usb-Livelybot_Livelybot_Communication_Board_2024051701-if0c"},
    {"serial_id": 2, "role": "FR", "port": "/dev/serial/by-id/usb-Livelybot_Livelybot_Communication_Board_2024051701-if0a"},
    {"serial_id": 3, "role": "RL", "port": "/dev/serial/by-id/usb-Livelybot_Livelybot_Communication_Board_2024051701-if08"},
    {"serial_id": 4, "role": "RR", "port": "/dev/serial/by-id/usb-Livelybot_Livelybot_Communication_Board_2024051701-if06"},
]
devices_path.write_text(yaml.safe_dump(devices, sort_keys=False, allow_unicode=True), encoding="utf-8")
hardware_path.write_text(yaml.safe_dump(hardware, sort_keys=False, allow_unicode=True), encoding="utf-8")
PY
cd "$repo"
./scripts/feedback.sh \
  "devices_config_path:=$tmp/devices.yaml" \
  "hardware_config_path:=$tmp/hardware.yaml" \
  once:=true
