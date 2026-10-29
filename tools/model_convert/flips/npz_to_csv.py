#!/usr/bin/env python3
"""Convert the RI-4438 reference NPZ into the runtime CSV format."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

from flip_model_contract import (
    ContractError,
    load_reference_npz,
    sha256_file,
    write_reference_csv,
)


SCRIPT_DIR = Path(__file__).resolve().parent
REPOSITORY_ROOT = SCRIPT_DIR.parents[2]
DEFAULT_INPUT = REPOSITORY_ROOT / "temp" / "ri4438_backflip.npz"
DEFAULT_OUTPUT = REPOSITORY_ROOT / "robot" / "ri_4530" / "policy" / "flips" / "backflip_reference.csv"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Convert a validated Flip reference NPZ to CSV")
    parser.add_argument("--input", default=str(DEFAULT_INPUT), help=f"source NPZ (default: {DEFAULT_INPUT})")
    parser.add_argument("--output", default=str(DEFAULT_OUTPUT), help=f"reference CSV (default: {DEFAULT_OUTPUT})")
    parser.add_argument("--force", action="store_true", help="replace an existing CSV")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    try:
        output = Path(args.output).expanduser().resolve()
        if output.exists() and not args.force:
            raise ContractError(f"output already exists: {output}; pass --force to replace it")
        reference = load_reference_npz(Path(args.input))
        write_reference_csv(reference, output)
        print(f"Converted {reference.frame_count} frames to {output}")
        print(f"source_npz_sha256={reference.source_sha256}")
        print(f"reference_csv_sha256={sha256_file(output)}")
        return 0
    except ContractError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print("ERROR: interrupted", file=sys.stderr)
        return 130


if __name__ == "__main__":
    sys.exit(main())

