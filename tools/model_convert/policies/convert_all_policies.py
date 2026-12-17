#!/usr/bin/env python3
"""Convert every RI-4530 ONNX policy artifact to an RK3588 RKNN model."""

from __future__ import annotations

import argparse
import hashlib
import importlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from typing import Sequence

import onnx


ROOT = Path(__file__).resolve().parents[3]
POLICY_ROOT = ROOT / "robot" / "ri_4530" / "policy"
FLIP_TOOL_ROOT = ROOT / "tools" / "model_convert" / "flips"
MANIFEST_PATH = POLICY_ROOT / ".rknn_conversion_manifest.json"


def _display_path(path: Path) -> Path:
    """Return a readable path without assuming it belongs to the repository."""
    try:
        return path.relative_to(ROOT)
    except ValueError:
        return path


def _sha256(path: Path) -> str:
    """Return the SHA256 digest of one model artifact."""
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _load_manifest() -> dict[str, dict[str, str]]:
    """Load the centralized ONNX-to-RKNN conversion records."""
    if not MANIFEST_PATH.is_file():
        return {}
    data = json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))
    if data.get("version") != 1 or not isinstance(data.get("models"), dict):
        raise ValueError(f"unsupported RKNN conversion manifest: {MANIFEST_PATH}")
    return data["models"]


def _write_manifest(models: dict[str, dict[str, str]]) -> None:
    """Atomically persist conversion records after a successful export."""
    temporary = MANIFEST_PATH.with_name(f".{MANIFEST_PATH.name}.tmp")
    temporary.write_text(
        json.dumps({"version": 1, "models": models}, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    temporary.replace(MANIFEST_PATH)


def _manifest_key(rknn_path: Path) -> str:
    """Return the repository-relative key for one RKNN artifact."""
    return rknn_path.relative_to(ROOT).as_posix()


def _conversion_matches(source_path: Path, rknn_path: Path, target: str,
                        models: dict[str, dict[str, str]]) -> bool:
    """Return whether the source, RKNN artifact, and target match the record."""
    if not rknn_path.is_file() or rknn_path.stat().st_size == 0:
        return False
    record = models.get(_manifest_key(rknn_path))
    if record is None:
        return False
    return (
        record.get("source_sha256") == _sha256(source_path)
        and record.get("rknn_sha256") == _sha256(rknn_path)
        and record.get("target") == target
    )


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


def _convert(onnx_path: Path, rknn_path: Path, target: str, force: bool,
             models: dict[str, dict[str, str]], source_path: Path | None = None) -> None:
    """Convert one fixed-shape ONNX graph to a non-quantized RKNN artifact."""
    identity_source = source_path if source_path is not None else onnx_path
    if not force and _conversion_matches(identity_source, rknn_path, target, models):
        print(
            f"SKIP matched: {_display_path(identity_source)} -> {_display_path(rknn_path)}"
        )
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
    models[_manifest_key(rknn_path)] = {
        "rknn_sha256": _sha256(rknn_path),
        "source": _display_path(identity_source).as_posix(),
        "source_sha256": _sha256(identity_source),
        "target": target,
    }
    _write_manifest(models)
    print(f"OK: {_display_path(onnx_path)} -> {_display_path(rknn_path)}")


def _convert_flip(direction: str, target: str, force: bool,
                  models: dict[str, dict[str, str]]) -> None:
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
    subprocess.run(
        [sys.executable, str(FLIP_TOOL_ROOT / "npz_to_csv.py"),
         "--input", str(npz_path), "--output", str(csv_path), "--force"],
        check=True,
    )
    if not force and _conversion_matches(source, rknn_path, target, models):
        print(f"SKIP matched: {_display_path(source)} -> {_display_path(rknn_path)}")
        return
    with tempfile.TemporaryDirectory(prefix=f"{direction}flip_action_") as directory:
        action_graph = Path(directory) / f"{direction}flip_action.onnx"
        extract_action_only_onnx(source, action_graph)
        _convert(action_graph, rknn_path, target, force, models, source_path=source)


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
    models = _load_manifest()
    for source, destination in _ordinary_policies():
        if not source.is_file():
            raise FileNotFoundError(source)
        _convert(source, destination, args.target, args.force, models)
    for direction in ("back", "front", "left", "right"):
        _convert_flip(direction, args.target, args.force, models)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
