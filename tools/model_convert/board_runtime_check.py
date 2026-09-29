#!/usr/bin/env python3
"""Board-side runtime verification for policy/himloco/policy.rknn.

The Toolkit2 simulator is not the deployment runtime. This tool loads the
converted RKNN through the *real* bundled librknnrt (1.6.0 on the RK3588
target) via rknn_smoke.c and compares its outputs against ONNX Runtime on the
shared golden vectors.

Usage:
    python3 board_runtime_check.py [--tolerance 0.02]
"""
from __future__ import annotations

import argparse
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))

import model_contract as mc  # noqa: E402

REPOSITORY_ROOT = SCRIPT_DIR.parents[1]
POLICY_DIRECTORY = (REPOSITORY_ROOT / "policy" / "himloco").resolve()
ONNX_PATH = POLICY_DIRECTORY / "policy.onnx"
RKNN_PATH = POLICY_DIRECTORY / "policy.rknn"
SMOKE_SOURCE = SCRIPT_DIR / "rknn_smoke.c"
RKNN_DIRECTORY = (REPOSITORY_ROOT / "rknn").resolve()
CASE_ORDER = ("zeros", "ramp", "modular", "history_sentinel")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tolerance", type=float, default=0.02)
    parser.add_argument("--mean-tolerance", type=float, default=0.01)
    args = parser.parse_args()

    for path in (ONNX_PATH, RKNN_PATH, SMOKE_SOURCE):
        if not path.is_file():
            print(f"ERROR: missing {path}", file=sys.stderr)
            return 2
    runtime = RKNN_DIRECTORY / "librknnrt.so"
    if not runtime.is_file():
        print(f"ERROR: missing bundled runtime {runtime}", file=sys.stderr)
        return 2

    inputs = mc.golden_inputs()
    stacked = np.stack([np.asarray(inputs[name], dtype=np.float32) for name in CASE_ORDER])
    onnx_outputs = mc.run_onnx_inference(ONNX_PATH, inputs)

    with tempfile.TemporaryDirectory(prefix="board_rknn_") as tmp:
        tmpdir = Path(tmp)
        inputs_bin = tmpdir / "inputs.bin"
        outputs_bin = tmpdir / "outputs.bin"
        binary = tmpdir / "rknn_smoke"
        stacked.tofile(inputs_bin)

        compile_command = [
            "gcc", "-O2", "-Wall", "-o", str(binary), str(SMOKE_SOURCE),
            f"-I{RKNN_DIRECTORY}", f"-L{RKNN_DIRECTORY}", "-lrknnrt",
            f"-Wl,-rpath,{RKNN_DIRECTORY}",
        ]
        print("$", " ".join(compile_command))
        compiled = subprocess.run(compile_command, capture_output=True, text=True)
        if compiled.returncode != 0:
            print(compiled.stdout)
            print(compiled.stderr, file=sys.stderr)
            print("ERROR: smoke test failed to compile", file=sys.stderr)
            return 2
        if compiled.stderr.strip():
            print(compiled.stderr.strip(), file=sys.stderr)

        run_command = [str(binary), str(RKNN_PATH), str(inputs_bin), str(outputs_bin)]
        print("$", " ".join(run_command))
        run = subprocess.run(run_command, capture_output=True, text=True)
        print(run.stdout, end="")
        if run.returncode != 0:
            print(run.stderr, file=sys.stderr)
            print("ERROR: board runtime rejected or failed on the model", file=sys.stderr)
            return 1

        rknn_outputs = np.fromfile(outputs_bin, dtype=np.float32).reshape(
            len(CASE_ORDER), mc.EXPECTED_OUTPUT_SHAPE[1]
        )

    print("\n=== ONNX Runtime (CPU) vs board librknnrt 1.6.0 ===")
    worst_max = 0.0
    worst_mean = 0.0
    failed = False
    for index, name in enumerate(CASE_ORDER):
        reference = np.asarray(onnx_outputs[name], dtype=np.float32).reshape(-1)
        candidate = rknn_outputs[index]
        delta = np.abs(reference - candidate)
        case_max = float(delta.max())
        case_mean = float(delta.mean())
        worst_max = max(worst_max, case_max)
        worst_mean = max(worst_mean, case_mean)
        status = "ok" if case_max <= args.tolerance else "FAIL"
        if case_max > args.tolerance:
            failed = True
        print(
            f"  {name:<17} max_abs={case_max:.8g} mean_abs={case_mean:.8g} "
            f"({status})"
        )

    print(f"\nworst max_abs={worst_max:.8g} (tol {args.tolerance})")
    print(f"worst mean_abs={worst_mean:.8g} (tol {args.mean_tolerance})")
    if failed or worst_mean > args.mean_tolerance:
        print("RESULT: FAIL")
        return 1
    print("RESULT: PASS -- RKNN 1.6.0 runtime loaded and ran the converted model")
    return 0


if __name__ == "__main__":
    sys.exit(main())
