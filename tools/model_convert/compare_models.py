#!/usr/bin/env python3
"""Compare the DreamWaQ policy files, ONNX graph and RKNN graph."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

import numpy as np
import torch

TOOLS_DIR = Path(__file__).resolve().parent
REPO_DIR = TOOLS_DIR.parents[1]
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from dreamwaq2onnx import (  # noqa: E402
    EXPECTED_INPUT_DIM,
    EXPECTED_NUM_ACTIONS,
    DreamWaQFusedPolicy,
)


def _test_input() -> np.ndarray:
    rng = np.random.default_rng(42)
    return rng.uniform(-1.0, 1.0, (1, EXPECTED_INPUT_DIM)).astype(np.float32)


def _policy_output(policy_dir: Path, x: np.ndarray) -> np.ndarray:
    model = DreamWaQFusedPolicy(policy_dir).eval()
    with torch.inference_mode():
        return model(torch.from_numpy(x)).cpu().numpy()


def _print_error(name: str, reference: np.ndarray, actual: np.ndarray) -> bool:
    if actual.shape != reference.shape:
        print(f"{name}: shape {actual.shape}, expected {reference.shape}")
        return False
    max_error = float(np.max(np.abs(reference - actual)))
    mean_error = float(np.mean(np.abs(reference - actual)))
    print(f"{name}: max_abs={max_error:.8f}, mean_abs={mean_error:.8f}")
    return max_error < 1e-4


def compare_onnx(policy_output: np.ndarray, onnx_path: Path, x: np.ndarray) -> bool:
    try:
        import onnxruntime as ort
    except ImportError:
        print("ONNX comparison skipped: onnxruntime is not installed")
        return True

    session = ort.InferenceSession(
        str(onnx_path), providers=["CPUExecutionProvider"]
    )
    output = np.asarray(session.run(["output"], {"input": x})[0])
    return _print_error("policy vs ONNX", policy_output, output)


def compare_rknn(
    onnx_path: Path, rknn_path: Path, x: np.ndarray, target: str
) -> bool:
    try:
        from rknn.api import RKNN
    except ImportError:
        print("RKNN comparison skipped: rknn-toolkit2 is not installed")
        return True

    try:
        import onnxruntime as ort
    except ImportError:
        print("RKNN comparison skipped: onnxruntime is not installed")
        return True

    session = ort.InferenceSession(
        str(onnx_path), providers=["CPUExecutionProvider"]
    )
    onnx_output = np.asarray(session.run(["output"], {"input": x})[0])

    rknn = RKNN()
    try:
        ret = rknn.load_rknn(str(rknn_path))
        if ret != 0:
            print(f"RKNN load failed: {ret}")
            return False
        ret = rknn.init_runtime(target=target)
        if ret != 0:
            print(f"RKNN runtime initialization failed: {ret}")
            return False
        rknn_output = np.asarray(rknn.inference(inputs=[x])).reshape(
            1, EXPECTED_NUM_ACTIONS
        )
    finally:
        rknn.release()
    return _print_error("ONNX vs RKNN", onnx_output, rknn_output)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Compare current DreamWaQ ri_4438 model representations"
    )
    parser.add_argument(
        "--policy-dir",
        default=str(REPO_DIR / "pt"),
    )
    parser.add_argument(
        "--onnx",
        default=str(REPO_DIR / "tools/model_convert/artifacts/dreamwaq_ri_4438.onnx"),
    )
    parser.add_argument(
        "--rknn",
        default=str(
            REPO_DIR / "src/quadruped_deploy/policy/dreamwaq_ri_4438.rknn"
        ),
    )
    parser.add_argument(
        "--target",
        default="rk3588",
        help="RKNN runtime target (default: rk3588; RK3588S uses rk3588)",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    policy_dir = Path(args.policy_dir).expanduser().resolve()
    onnx_path = Path(args.onnx).expanduser().resolve()
    rknn_path = Path(args.rknn).expanduser().resolve()

    if not policy_dir.is_dir():
        print(f"Policy directory not found: {policy_dir}")
        return 1
    if not onnx_path.is_file():
        print(f"ONNX model not found: {onnx_path}")
        return 1
    if not rknn_path.is_file():
        print(f"RKNN model not found: {rknn_path}")
        return 1

    x = _test_input()
    policy_output = _policy_output(policy_dir, x)
    if policy_output.shape != (1, EXPECTED_NUM_ACTIONS):
        print(f"Policy output shape {policy_output.shape} is invalid")
        return 1
    print(f"Policy output: {policy_output[0]}")

    ok = compare_onnx(policy_output, onnx_path, x)
    ok = compare_rknn(onnx_path, rknn_path, x, args.target) and ok
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
