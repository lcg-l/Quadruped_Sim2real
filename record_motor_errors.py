#!/usr/bin/env python3

import runpy
import sys
from pathlib import Path


def main() -> int:
    script_path = Path(__file__).resolve().parent / "scripts" / "record_motor_errors.py"
    if not script_path.exists():
        raise SystemExit(f"找不到脚本: {script_path}")
    runpy.run_path(str(script_path), run_name="__main__")
    return 0


if __name__ == "__main__":
    sys.exit(main())