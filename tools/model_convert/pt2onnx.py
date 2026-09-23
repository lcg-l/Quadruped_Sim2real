#!/usr/bin/env python3
"""Convert a TorchScript policy to the RI-4438 HIM ONNX contract.

The deployment model is normally supplied as ONNX directly. This helper is
kept for training checkpoints that still need conversion, but it uses the
same strict 47 x 6 = 282 input and 12-action contract as ``onnx2rknn.py``.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

try:
    from model_contract import (
        EXPECTED_ACTION_SIZE,
        EXPECTED_HISTORY_LENGTH,
        EXPECTED_INPUT_NAME,
        EXPECTED_INPUT_SHAPE,
        EXPECTED_OUTPUT_NAME,
        EXPECTED_OUTPUT_SHAPE,
        EXPECTED_SINGLE_OBSERVATION_SIZE,
        ContractError,
        print_contract,
        validate_onnx,
    )
except ImportError as exc:  # pragma: no cover - only reached for packaging mistakes
    print(
        "ERROR: model_contract.py is missing or cannot be imported from "
        f"{Path(__file__).resolve().parent}: {exc}",
        file=sys.stderr,
    )
    sys.exit(2)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Convert TorchScript policy to RI-4438 HIM ONNX"
    )
    parser.add_argument("--pt", required=True, help="Input TorchScript .pt file path")
    parser.add_argument("--onnx", required=True, help="Output .onnx file path")
    parser.add_argument(
        "--num-single-obs", type=int, default=EXPECTED_SINGLE_OBSERVATION_SIZE
    )
    parser.add_argument("--frame-stack", type=int, default=EXPECTED_HISTORY_LENGTH)
    parser.add_argument("--num-actions", type=int, default=EXPECTED_ACTION_SIZE)
    parser.add_argument("--opset", type=int, default=17, help="ONNX opset version")
    parser.add_argument(
        "--skip-checker",
        "--skip-verify",
        dest="skip_checker",
        action="store_true",
        help="Skip onnx.checker only; shape/name/dtype validation remains mandatory",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Print planned conversion without loading or writing model files",
    )
    return parser.parse_args()


def _validate_dimensions(args: argparse.Namespace) -> None:
    expected = {
        "--num-single-obs": (args.num_single_obs, EXPECTED_SINGLE_OBSERVATION_SIZE),
        "--frame-stack": (args.frame_stack, EXPECTED_HISTORY_LENGTH),
        "--num-actions": (args.num_actions, EXPECTED_ACTION_SIZE),
    }
    errors = [
        f"{name}={actual} (required {required})"
        for name, (actual, required) in expected.items()
        if actual != required
    ]
    if errors:
        raise ContractError(
            "the RI-4438 HIM contract is fixed at 47 values x 6 frames = 282 "
            "input values and 12 actions; refusing legacy/alternate dimensions: "
            + ", ".join(errors)
        )


def _load_torch():
    try:
        import torch  # type: ignore
    except ImportError as exc:
        raise ContractError(
            "TorchScript conversion requires PyTorch. Install a compatible "
            "CPU PyTorch package in the conversion environment, or use the "
            "provided ONNX model directly."
        ) from exc
    return torch


def _single_tensor_output(output, torch):
    if isinstance(output, (tuple, list)):
        if len(output) != 1:
            raise ContractError(
                f"TorchScript policy returned {len(output)} outputs; expected one "
                f"tensor with shape {list(EXPECTED_OUTPUT_SHAPE)}"
            )
        output = output[0]
    if not hasattr(output, "shape"):
        raise ContractError("TorchScript policy output has no tensor shape")
    if tuple(int(dim) for dim in output.shape) != EXPECTED_OUTPUT_SHAPE:
        raise ContractError(
            f"TorchScript policy output shape={list(output.shape)!r}, expected "
            f"{list(EXPECTED_OUTPUT_SHAPE)!r}"
        )
    if output.dtype != torch.float32:
        raise ContractError(
            f"TorchScript policy output dtype={output.dtype}, expected torch.float32"
        )
    return output


def main() -> int:
    args = parse_args()
    try:
        _validate_dimensions(args)
        pt_path = Path(args.pt).expanduser().resolve()
        onnx_path = Path(args.onnx).expanduser().resolve()
        if not pt_path.is_file():
            raise ContractError(f"TorchScript model not found: {pt_path}")

        if args.dry_run:
            print(f"DRY-RUN: would load TorchScript: {pt_path}")
            print(
                "DRY-RUN: would export ONNX "
                f"{list(EXPECTED_INPUT_SHAPE)} ({EXPECTED_INPUT_NAME}) -> "
                f"{list(EXPECTED_OUTPUT_SHAPE)} ({EXPECTED_OUTPUT_NAME})"
            )
            print(f"DRY-RUN: would write: {onnx_path}")
            return 0

        torch = _load_torch()
        onnx_path.parent.mkdir(parents=True, exist_ok=True)

        print(f"--> Loading TorchScript model: {pt_path}")
        try:
            model = torch.jit.load(str(pt_path), map_location=torch.device("cpu"))
        except Exception as exc:
            raise ContractError(f"failed to load TorchScript model: {exc}") from exc
        model.eval()

        dummy_input = torch.zeros(EXPECTED_INPUT_SHAPE, dtype=torch.float32)
        with torch.no_grad():
            output = _single_tensor_output(model(dummy_input), torch)
        print(f"TorchScript input shape: {list(dummy_input.shape)}")
        print(f"TorchScript output shape: {list(output.shape)}")

        print(f"--> Exporting ONNX model: {onnx_path}")
        try:
            torch.onnx.export(
                model,
                dummy_input,
                str(onnx_path),
                export_params=True,
                opset_version=args.opset,
                do_constant_folding=True,
                input_names=[EXPECTED_INPUT_NAME],
                output_names=[EXPECTED_OUTPUT_NAME],
            )
        except Exception as exc:
            raise ContractError(f"TorchScript -> ONNX export failed: {exc}") from exc
        print("ONNX export complete")

        contract = validate_onnx(onnx_path, run_checker=not args.skip_checker)
        print_contract(contract)
        return 0
    except ContractError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print("ERROR: interrupted", file=sys.stderr)
        return 130


if __name__ == "__main__":
    sys.exit(main())
