#!/usr/bin/env python3
"""Convert TorchScript .pt policy model to ONNX."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

import torch


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Convert TorchScript .pt to ONNX")
    parser.add_argument("--pt", required=True, help="Input TorchScript .pt file path")
    parser.add_argument("--onnx", required=True, help="Output .onnx file path")
    parser.add_argument("--num-single-obs", type=int, default=45, help="Single frame obs dim")
    parser.add_argument("--frame-stack", type=int, default=6, help="Frame stack count")
    parser.add_argument("--num-actions", type=int, default=12, help="Expected action dim")
    parser.add_argument("--opset", type=int, default=11, help="ONNX opset version")
    parser.add_argument("--skip-verify", action="store_true", help="Skip ONNX checker")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    pt_path = Path(args.pt).expanduser().resolve()
    onnx_path = Path(args.onnx).expanduser().resolve()

    if not pt_path.exists():
        print(f"Error: PT model not found: {pt_path}")
        return 1

    onnx_path.parent.mkdir(parents=True, exist_ok=True)
    num_obs = args.num_single_obs * args.frame_stack

    print(f"--> Loading TorchScript model: {pt_path}")
    model = torch.jit.load(str(pt_path), map_location=torch.device("cpu"))
    model.eval()
    print("done")

    dummy_input = torch.randn(1, num_obs)
    with torch.no_grad():
        output = model(dummy_input)
        out_dim = output.shape[-1] if hasattr(output, "shape") else len(output)
        print(f"Model input shape: {dummy_input.shape}")
        print(f"Model output shape: {output.shape}")

    if out_dim != args.num_actions:
        print(f"Warning: expected output dim={args.num_actions}, got {out_dim}")

    print(f"--> Exporting ONNX model: {onnx_path}")
    torch.onnx.export(
        model,
        dummy_input,
        str(onnx_path),
        export_params=True,
        opset_version=args.opset,
        do_constant_folding=True,
        input_names=["input"],
        output_names=["output"],
    )
    print("done")

    if args.skip_verify:
        print("Skip ONNX verification")
        return 0

    print("--> Verifying ONNX model...")
    try:
        import onnx

        onnx_model = onnx.load(str(onnx_path))
        onnx.checker.check_model(onnx_model)
        print("ONNX model verified")
    except ImportError:
        print("Warning: onnx package not installed, skipping verification")
    except Exception as exc:
        print(f"Warning: ONNX verification failed: {exc}")

    return 0


if __name__ == "__main__":
    sys.exit(main())