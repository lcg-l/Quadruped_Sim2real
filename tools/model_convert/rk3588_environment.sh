#!/usr/bin/env bash
# Shared preflight for RK3588-local ONNX-to-RKNN conversion.

sim2real_require_rk3588_conversion_environment() {
  local repository_root="$1"
  local python_bin="${2:-python3}"
  local detected_platform

  # Ignore SIM2REAL_PLATFORM overrides: conversion must run on physical RK3588 hardware.
  source "$repository_root/scripts/platform.sh"
  detected_platform="$(SIM2REAL_PLATFORM=auto sim2real_platform)"
  if [[ "$detected_platform" != rk3588 ]]; then
    echo "ERROR: ONNX-to-RKNN conversion must run on the physical RK3588 board; detected: $detected_platform." >&2
    echo "ERROR: Orin only consumes ONNX and must not install or run RKNN Toolkit2." >&2
    return 1
  fi
  if ! command -v "$python_bin" >/dev/null 2>&1; then
    echo "ERROR: Python interpreter not found: $python_bin" >&2
    return 1
  fi

  "$python_bin" - <<'PY'
from __future__ import annotations

from importlib import metadata
from pathlib import Path
import platform
import sys

errors: list[str] = []
if sys.version_info[:2] != (3, 10):
    errors.append(f"Python 3.10 is required, got {platform.python_version()}")
if sys.prefix != sys.base_prefix:
    errors.append(f"virtual environments are not supported, got prefix {sys.prefix}")
if platform.machine().lower() not in {"aarch64", "arm64"}:
    errors.append(f"AArch64 is required, got {platform.machine()}")

expected = {"onnx": "1.16.1", "rknn-toolkit2": "2.3.2"}
for distribution, required_version in expected.items():
    try:
        actual_version = metadata.version(distribution)
    except metadata.PackageNotFoundError:
        errors.append(f"missing {distribution} {required_version}")
        continue
    if actual_version != required_version:
        errors.append(
            f"{distribution} must be {required_version}, got {actual_version}"
        )

try:
    import onnx  # noqa: F401
    from rknn.api import RKNN  # noqa: F401
except Exception as exc:  # pylint: disable=broad-exception-caught
    errors.append(f"failed to import ONNX/RKNN Toolkit2: {exc}")

if errors:
    for error in errors:
        print(f"ERROR: {error}", file=sys.stderr)
    print(
        "ERROR: install the pinned system-Python packages listed in "
        "docs/dependencies_rk3588.md",
        file=sys.stderr,
    )
    raise SystemExit(1)

print(
    f"RK3588 conversion environment OK: {Path(sys.executable).resolve()} "
    f"(onnx {expected['onnx']}, rknn-toolkit2 {expected['rknn-toolkit2']})"
)
PY
}
