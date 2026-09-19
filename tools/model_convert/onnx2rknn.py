#!/usr/bin/env python3
"""Convert the fixed-shape DreamWaQ ONNX graph to RKNN."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys


EXPECTED_INPUT_DIM = 45 * 5
EXPECTED_ACTION_DIM = 12


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Convert the DreamWaQ ri_4438 ONNX graph to RKNN"
    )
    parser.add_argument("--onnx", required=True, help="Input ONNX path")
    parser.add_argument("--rknn", required=True, help="Output RKNN path")
    parser.add_argument(
        "--target",
        default="rk3588",
        help="Target Rockchip platform (RK3588S uses rk3588)",
    )
    parser.add_argument(
        "--quantize",
        action="store_true",
        help="Enable RKNN post-training quantization",
    )
    parser.add_argument(
        "--dataset",
        default=None,
        help="Calibration dataset list required by quantized builds",
    )
    return parser.parse_args()


def _check_onnx_shape(onnx_path: Path) -> None:
    try:
        import onnx
    except ImportError:
        return

    model = onnx.load(str(onnx_path))
    onnx.checker.check_model(model)
    if len(model.graph.input) != 1 or len(model.graph.output) != 1:
        raise ValueError("DreamWaQ ONNX graph must have exactly one input and one output")

    input_tensor = model.graph.input[0]
    output_tensor = model.graph.output[0]
    input_dims = [
        dimension.dim_value for dimension in input_tensor.type.tensor_type.shape.dim
    ]
    output_dims = [
        dimension.dim_value for dimension in output_tensor.type.tensor_type.shape.dim
    ]
    if input_dims != [1, EXPECTED_INPUT_DIM]:
        raise ValueError(
            f"Unexpected ONNX input shape {input_dims}; "
            f"expected [1, {EXPECTED_INPUT_DIM}]"
        )
    if output_dims != [1, EXPECTED_ACTION_DIM]:
        raise ValueError(
            f"Unexpected ONNX output shape {output_dims}; "
            f"expected [1, {EXPECTED_ACTION_DIM}]"
        )


def main() -> int:
    args = parse_args()
    onnx_path = Path(args.onnx).expanduser().resolve()
    rknn_path = Path(args.rknn).expanduser().resolve()

    if not onnx_path.is_file():
        print(f"Error: ONNX model not found: {onnx_path}")
        return 1
    if args.quantize and not args.dataset:
        print("Error: --dataset is required when --quantize is enabled")
        return 1
    if args.dataset and not Path(args.dataset).expanduser().is_file():
        print(f"Error: calibration dataset not found: {args.dataset}")
        return 1

    try:
        _check_onnx_shape(onnx_path)
    except Exception as exc:
        print(f"Error: invalid DreamWaQ ONNX graph: {exc}")
        return 1

    try:
        from rknn.api import RKNN
    except ImportError as exc:
        print(
            "Error: rknn-toolkit2 is required for ONNX -> RKNN conversion: "
            f"{exc}"
        )
        return 1

    rknn_path.parent.mkdir(parents=True, exist_ok=True)
    rknn = RKNN()
    try:
        ret = rknn.config(target_platform=args.target)
        if ret != 0:
            print(f"Error: rknn.config failed: {ret}")
            return ret

        print(f"--> Loading ONNX: {onnx_path}")
        ret = rknn.load_onnx(
            model=str(onnx_path),
            inputs=["input"],
            input_size_list=[[1, EXPECTED_INPUT_DIM]],
        )
        if ret != 0:
            print(f"Error: rknn.load_onnx failed: {ret}")
            return ret

        print(
            f"--> Building RKNN target={args.target} "
            f"quantize={args.quantize}"
        )
        build_kwargs = {"do_quantization": args.quantize}
        if args.dataset:
            build_kwargs["dataset"] = str(
                Path(args.dataset).expanduser().resolve()
            )
        ret = rknn.build(**build_kwargs)
        if ret != 0:
            print(f"Error: rknn.build failed: {ret}")
            return ret

        print(f"--> Exporting RKNN: {rknn_path}")
        ret = rknn.export_rknn(str(rknn_path))
        if ret != 0:
            print(f"Error: rknn.export_rknn failed: {ret}")
            return ret
        print("RKNN export done")
        return 0
    finally:
        rknn.release()


if __name__ == "__main__":
    sys.exit(main())
