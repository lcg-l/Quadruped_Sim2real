#!/usr/bin/env python3
"""Regenerate golden/himloco_golden.json for the currently pinned policy.onnx.

The fixture locks the CPU (ONNX Runtime) outputs of the deployed model for the
deterministic inputs produced by ``model_contract.golden_inputs()``. It must be
regenerated whenever the pinned ONNX legitimately changes.

Usage:
    python3 refresh_golden.py                # rewrite the fixture in place
    python3 refresh_golden.py --check        # verify the existing fixture only
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))

import model_contract as mc  # noqa: E402

REPOSITORY_ROOT = SCRIPT_DIR.parents[1]
POLICY_DIRECTORY = (REPOSITORY_ROOT / "policy" / "himloco").resolve()
ONNX_PATH = POLICY_DIRECTORY / "policy.onnx"
GOLDEN_PATH = SCRIPT_DIR / "golden" / "himloco_golden.json"

# Frames listed current -> oldest, matching the exported ABI.
FRAME_SENTINELS_CURRENT_TO_OLDEST = [0.10, 0.08, 0.06, 0.04, 0.02, 0.0]


def build_fixture(onnx_path: Path) -> dict:
    inputs = mc.golden_inputs()
    outputs = mc.run_onnx_inference(onnx_path, inputs)

    cases = {}
    for name, input_value in inputs.items():
        array = np.asarray(input_value, dtype=np.float32)
        case = {
            "input_sha256": hashlib.sha256(array.tobytes()).hexdigest(),
            "actions": [float(v) for v in np.asarray(outputs[name]).reshape(-1)],
        }
        if name == "history_sentinel":
            case["frame_sentinels_current_to_oldest"] = list(
                FRAME_SENTINELS_CURRENT_TO_OLDEST
            )
        cases[name] = case

    return {
        "schema_version": mc.SCHEMA_VERSION,
        "source_onnx_sha256": mc.sha256_file(onnx_path),
        "training_history_order": mc.TRAINING_HISTORY_ORDER,
        "onnx_input_history_order": mc.HISTORY_ORDER,
        "history_transform": mc.HISTORY_TRANSFORM,
        "cases": cases,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="verify, do not write")
    args = parser.parse_args()

    actual_sha = mc.sha256_file(ONNX_PATH)
    print(f"policy.onnx sha256: {actual_sha}")
    if actual_sha != mc.EXPECTED_ONNX_SHA256:
        print(
            f"ERROR: sha256 does not match EXPECTED_ONNX_SHA256 "
            f"({mc.EXPECTED_ONNX_SHA256})",
            file=sys.stderr,
        )
        return 2

    fixture = build_fixture(ONNX_PATH)
    rendered = json.dumps(fixture, indent=2) + "\n"

    if args.check:
        existing = json.loads(GOLDEN_PATH.read_text(encoding="utf-8"))
        if existing == fixture:
            print(f"golden fixture is current: {GOLDEN_PATH}")
            return 0
        print("ERROR: golden fixture differs from freshly computed outputs", file=sys.stderr)
        return 1

    existing_sha = None
    if GOLDEN_PATH.is_file():
        existing_sha = json.loads(GOLDEN_PATH.read_text(encoding="utf-8")).get(
            "source_onnx_sha256"
        )
    GOLDEN_PATH.write_text(rendered, encoding="utf-8")
    print(f"golden fixture rewritten: {GOLDEN_PATH}")
    if existing_sha and existing_sha != fixture["source_onnx_sha256"]:
        print(f"  previous source_onnx_sha256: {existing_sha}")
    print(f"  new source_onnx_sha256:      {fixture['source_onnx_sha256']}")
    for name, case in fixture["cases"].items():
        first = ", ".join(f"{v:+.6f}" for v in case["actions"][:4])
        print(f"  case {name}: [{first}, ...]")
    return 0


if __name__ == "__main__":
    sys.exit(main())
