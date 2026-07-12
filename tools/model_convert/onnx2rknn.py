#!/usr/bin/env python3
"""Convert ONNX policy model to RKNN."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

from rknn.api import RKNN


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Convert ONNX to RKNN")
    parser.add_argument("--onnx", required=True, help="Input .onnx file path")
    parser.add_argument("--rknn", required=True, help="Output .rknn file path")
    parser.add_argument("--target", default="rk3588", help="RKNN target platform (RK3588/RK3588S: rk3588)")
    parser.add_argument("--num-single-obs", type=int, default=45, help="Single frame obs dim")
    parser.add_argument("--frame-stack", type=int, default=6, help="Frame stack count")
    parser.add_argument("--quantize", action="store_true", help="Enable quantization")
    parser.add_argument("--dataset", help="Calibration dataset list required for quantization")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    onnx_path = Path(args.onnx).expanduser().resolve()
    rknn_path = Path(args.rknn).expanduser().resolve()

    if not onnx_path.exists():
        print(f"Error: ONNX model not found: {onnx_path}")
        return 1
    if args.quantize and not args.dataset:
        print("Error: --dataset is required with --quantize")
        return 2

    dataset_path = None
    if args.dataset:
        dataset_path = Path(args.dataset).expanduser().resolve()
        if not dataset_path.exists():
            print(f"Error: calibration dataset not found: {dataset_path}")
            return 1

    rknn_path.parent.mkdir(parents=True, exist_ok=True)
    num_obs = args.num_single_obs * args.frame_stack

    rknn = RKNN()
    try:
        ret = rknn.config(target_platform=args.target)
        if ret != 0:
            print("Error: rknn.config failed")
            return ret

        print(f"--> Loading ONNX: {onnx_path}")
        ret = rknn.load_onnx(
            model=str(onnx_path),
            inputs=["input"],
            input_size_list=[[1, num_obs]],
        )
        if ret != 0:
            print("Error: rknn.load_onnx failed")
            return ret

        print(f"--> Building RKNN (quantize={args.quantize})")
        ret = rknn.build(
            do_quantization=args.quantize,
            dataset=str(dataset_path) if dataset_path else None,
        )
        if ret != 0:
            print("Error: rknn.build failed")
            return ret

        print(f"--> Exporting RKNN: {rknn_path}")
        ret = rknn.export_rknn(str(rknn_path))
        if ret != 0:
            print("Error: rknn.export_rknn failed")
            return ret

        print("RKNN export done")
        return 0
    finally:
        rknn.release()


if __name__ == "__main__":
    sys.exit(main())
