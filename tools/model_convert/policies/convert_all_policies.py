#!/usr/bin/env python3
"""Convert every RI-4530 ONNX policy artifact to an RK3588 RKNN model."""

from __future__ import annotations

import argparse
import importlib
from pathlib import Path
import subprocess
import sys
import tempfile
from typing import Sequence

import onnx


ROOT = Path(__file__).resolve().parents[3]
POLICY_ROOT = ROOT / "robot" / "ri_4530" / "policy"
FLIP_TOOL_ROOT = ROOT / "tools" / "model_convert" / "flips"


def _display_path(path: Path) -> Path:
    """Return a readable path without assuming it belongs to the repository."""
    try:
        return path.relative_to(ROOT)
    except ValueError:
        return path


def _shape(value: onnx.ValueInfoProto) -> list[int]:
    """Return a fixed batch-one tensor shape for RKNN conversion."""
    result: list[int] = []
    for axis, dimension in enumerate(value.type.tensor_type.shape.dim):
        if dimension.dim_value > 0:
            result.append(dimension.dim_value)
        elif axis == 0:
            result.append(1)
        else:
            raise ValueError(f"dynamic non-batch dimension in {value.name}")
    return result


def _convert(onnx_path: Path, rknn_path: Path, target: str, force: bool) -> None:
    """Convert one fixed-shape ONNX graph to a non-quantized RKNN artifact."""
    if rknn_path.exists() and not force:
        print(f"SKIP existing: {rknn_path}")
        return
    model = onnx.load(str(onnx_path), load_external_data=True)
    onnx.checker.check_model(model)
    inputs = [value.name for value in model.graph.input]
    shapes = [_shape(value) for value in model.graph.input]
    rknn_module = importlib.import_module("rknn.api")
    rknn = rknn_module.RKNN(verbose=False)
    temporary = rknn_path.with_name(f".{rknn_path.name}.tmp")
    temporary.unlink(missing_ok=True)
    try:
        if rknn.config(target_platform=target) not in (0, None):
            raise RuntimeError("rknn.config failed")
        if rknn.load_onnx(model=str(onnx_path), inputs=inputs,
                          input_size_list=shapes) not in (0, None):
            raise RuntimeError("rknn.load_onnx failed")
        if rknn.build(do_quantization=False) not in (0, None):
            raise RuntimeError("rknn.build failed")
        if rknn.export_rknn(str(temporary)) not in (0, None):
            raise RuntimeError("rknn.export_rknn failed")
    finally:
        rknn.release()
    if not temporary.is_file() or temporary.stat().st_size == 0:
        raise RuntimeError(f"RKNN export is empty: {temporary}")
    temporary.replace(rknn_path)
    print(f"OK: {_display_path(onnx_path)} -> {_display_path(rknn_path)}")


def _convert_flip(direction: str, target: str, force: bool) -> None:
    """Convert one Flip policy without retaining its intermediate ONNX graph."""
    sys.path.insert(0, str(FLIP_TOOL_ROOT))
    from flip_model_contract import extract_action_only_onnx  # pylint: disable=import-outside-toplevel

    flip_root = POLICY_ROOT / "flips"
    source = flip_root / f"{direction}flip.onnx"
    stale_action_graph = flip_root / f"{direction}flip_action.onnx"
    npz_path = flip_root / "npz" / f"ri4438_{direction}flip.npz"
    csv_path = flip_root / f"{direction}flip_reference.csv"
    rknn_path = flip_root / f"{direction}flip.rknn"
    stale_action_graph.unlink(missing_ok=True)
    with tempfile.TemporaryDirectory(prefix=f"{direction}flip_action_") as directory:
        action_graph = Path(directory) / f"{direction}flip_action.onnx"
        extract_action_only_onnx(source, action_graph)
        subprocess.run(
            [sys.executable, str(FLIP_TOOL_ROOT / "npz_to_csv.py"),
             "--input", str(npz_path), "--output", str(csv_path), "--force"],
            check=True,
        )
        _convert(action_graph, rknn_path, target, force)


def _ordinary_policies() -> Sequence[tuple[Path, Path]]:
    """Return all non-Flip policy source and destination pairs."""
    relative_models = (
        "get_up/policy.onnx",
        "locomotion/handstand/policy.onnx",
        "locomotion/inverted/policy.onnx",
        "locomotion/trot/policy.onnx",
        "locomotion/vision/policy.onnx",
        "rolls/left.onnx",
        "rolls/right.onnx",
    )
    return tuple(
        (POLICY_ROOT / relative,
         (POLICY_ROOT / relative).with_suffix(".rknn"))
        for relative in relative_models
    )


def main() -> int:
    """Parse command-line options and convert every installed policy."""
    parser = argparse.ArgumentParser()
    parser.add_argument("--target", default="rk3588", choices=("rk3588", "rk3588s"))
    parser.add_argument("--force", action="store_true")
    args = parser.parse_args()
    for source, destination in _ordinary_policies():
        if not source.is_file():
            raise FileNotFoundError(source)
        _convert(source, destination, args.target, args.force)
    for direction in ("back", "front", "left", "right"):
        _convert_flip(direction, args.target, args.force)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
