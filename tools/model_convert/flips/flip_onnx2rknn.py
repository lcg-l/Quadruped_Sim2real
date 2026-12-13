#!/usr/bin/env python3
"""Validate and convert the RI-4438 Flip Tracking policy to RKNN.

The source graph has two inputs and reference lookup outputs.  This tool keeps
the reference outside RKNN and extracts an action-only graph with the contract
``obs[1,69] -> actions[1,12]`` before conversion.
"""

from __future__ import annotations

import argparse
from importlib import metadata as importlib_metadata
import importlib
import os
from pathlib import Path
import sys
import tempfile
from typing import Any, Dict, Mapping, Sequence, Tuple

import numpy as np

from flip_model_contract import (
    ACTION_SHAPE,
    ContractError,
    DEFAULT_JOINT_POSITION,
    ACTION_SCALE,
    FRAME_DT_SECONDS,
    JOINT_ORDER,
    OBS_INPUT_NAME,
    OBS_SHAPE,
    POLICY_HZ,
    QUATERNION_ORDER,
    compare_action_outputs,
    deterministic_observations,
    extract_action_only_onnx,
    load_reference_csv,
    load_reference_npz,
    graph_input_dependencies,
    run_onnx_actions,
    sha256_file,
    validate_action_only_onnx,
    validate_source_onnx,
    write_reference_csv,
    yaml_compatible_write,
)


SCRIPT_DIR = Path(__file__).resolve().parent
REPOSITORY_ROOT = SCRIPT_DIR.parents[2]
DEFAULT_POLICY_DIR = REPOSITORY_ROOT / "robot" / "ri_4530" / "policy" / "flips"
DEFAULT_DIRECTION = "back"
SOURCE_ONNX_TEMPLATE = "{direction}flip.onnx"
SOURCE_NPZ_TEMPLATE = "ri4438_{direction}flip.npz"
ACTION_ONLY_ONNX_TEMPLATE = "{direction}flip_action.onnx"
REFERENCE_CSV_TEMPLATE = "{direction}flip_reference.csv"
RKNN_TEMPLATE = "{direction}flip.rknn"
METADATA_TEMPLATE = "{direction}flip_metadata.yaml"
DEFAULT_ONNX = DEFAULT_POLICY_DIR / SOURCE_ONNX_TEMPLATE.format(direction=DEFAULT_DIRECTION)
DEFAULT_NPZ = DEFAULT_POLICY_DIR / SOURCE_NPZ_TEMPLATE.format(direction=DEFAULT_DIRECTION)
DEFAULT_ACTION_ONLY_ONNX = DEFAULT_POLICY_DIR / ACTION_ONLY_ONNX_TEMPLATE.format(direction=DEFAULT_DIRECTION)
DEFAULT_REFERENCE_CSV = DEFAULT_POLICY_DIR / REFERENCE_CSV_TEMPLATE.format(direction=DEFAULT_DIRECTION)
DEFAULT_RKNN = DEFAULT_POLICY_DIR / RKNN_TEMPLATE.format(direction=DEFAULT_DIRECTION)
DEFAULT_METADATA = DEFAULT_POLICY_DIR / METADATA_TEMPLATE.format(direction=DEFAULT_DIRECTION)
DEFAULT_MAX_ABS_TOLERANCE = 0.02
DEFAULT_MEAN_ABS_TOLERANCE = 0.01


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Validate one RI-4438 Flip ONNX and convert its action-only graph to RKNN"
    )
    parser.add_argument("--onnx", default=str(DEFAULT_ONNX), help="source ONNX")
    parser.add_argument("--npz", default=str(DEFAULT_NPZ), help="source reference NPZ")
    parser.add_argument("--reference-csv", default=str(DEFAULT_REFERENCE_CSV), help="runtime reference CSV")
    parser.add_argument("--action-only-onnx", default=str(DEFAULT_ACTION_ONLY_ONNX), help="obs -> actions ONNX")
    parser.add_argument("--rknn", default=str(DEFAULT_RKNN), help="RKNN output")
    parser.add_argument("--metadata", default=str(DEFAULT_METADATA), help="metadata YAML output")
    parser.add_argument("--direction", default=DEFAULT_DIRECTION,
                        choices=("back", "front", "left", "right"),
                        help="flip direction used in generated metadata")
    parser.add_argument("--target", default="rk3588", choices=("rk3588", "rk3588s"))
    parser.add_argument("--force", action="store_true", help="replace existing generated artifacts")
    parser.add_argument("--validate-only", action="store_true", help="validate and run CPU parity without RKNN conversion")
    parser.add_argument("--dry-run", action="store_true", help="print resolved paths and checks without writing artifacts")
    parser.add_argument("--skip-checker", action="store_true", help="skip onnx.checker")
    parser.add_argument("--skip-cpu-parity", action="store_true", help="skip ONNX Runtime parity; not recommended")
    parser.add_argument("--skip-reference-csv", action="store_true", help="do not create or validate the reference CSV")
    parser.add_argument("--max-abs-tolerance", type=float, default=DEFAULT_MAX_ABS_TOLERANCE)
    parser.add_argument("--mean-abs-tolerance", type=float, default=DEFAULT_MEAN_ABS_TOLERANCE)
    return parser.parse_args()


def _resolve(path: str) -> Path:
    candidate = Path(path).expanduser()
    if not candidate.is_absolute():
        candidate = Path.cwd() / candidate
    return candidate.resolve(strict=False)


def _ensure_output_policy(path: Path, suffix: str, name: str) -> None:
    if path.suffix.lower() != suffix:
        raise ContractError(f"{name} must use {suffix}: {path}")


def _validate_output_paths(args: argparse.Namespace) -> Tuple[Path, Path, Path, Path, Path, Path]:
    onnx_path = _resolve(args.onnx)
    npz_path = _resolve(args.npz)
    csv_path = _resolve(args.reference_csv)
    action_path = _resolve(args.action_only_onnx)
    rknn_path = _resolve(args.rknn)
    metadata_path = _resolve(args.metadata)
    _ensure_output_policy(onnx_path, ".onnx", "source ONNX")
    _ensure_output_policy(npz_path, ".npz", "source NPZ")
    _ensure_output_policy(csv_path, ".csv", "reference CSV")
    _ensure_output_policy(action_path, ".onnx", "action-only ONNX")
    _ensure_output_policy(rknn_path, ".rknn", "RKNN output")
    if metadata_path.suffix.lower() not in {".yaml", ".yml"}:
        raise ContractError(f"metadata must be YAML: {metadata_path}")
    if len({action_path, rknn_path, metadata_path}) != 3:
        raise ContractError("action-only ONNX, RKNN, and metadata paths must be different")
    for path, label in ((rknn_path, "RKNN output"), (metadata_path, "metadata output")):
        if path.exists() and path.is_symlink():
            raise ContractError(f"{label} must not be a symbolic link: {path}")
    if not args.force and not args.validate_only and not args.dry_run:
        existing = [str(path) for path in (action_path, rknn_path, metadata_path) if path.exists()]
        if existing:
            raise ContractError("generated output already exists; pass --force: " + ", ".join(existing))
    return onnx_path, npz_path, csv_path, action_path, rknn_path, metadata_path


def _toolkit_version(module: Any) -> str:
    for distribution in ("rknn-toolkit2", "rknn_toolkit2"):
        try:
            return importlib_metadata.version(distribution)
        except importlib_metadata.PackageNotFoundError:
            pass
    return str(getattr(module, "__version__", "unknown"))


def _load_rknn_class() -> Tuple[Any, str]:
    try:
        module = importlib.import_module("rknn.api")
        klass = getattr(module, "RKNN")
    except (AttributeError, ImportError, ModuleNotFoundError) as exc:
        raise ContractError("RKNN Toolkit2 is unavailable; install the host conversion wheel") from exc
    return klass, _toolkit_version(module)


def _require_success(operation: str, result: Any) -> None:
    if result not in (0, None):
        raise ContractError(f"{operation} failed with return code {result}")


def _rknn_simulator_outputs(rknn: Any, observations: Sequence[np.ndarray]) -> Tuple[np.ndarray, ...]:
    outputs = []
    try:
        _require_success("rknn.init_runtime(simulator)", rknn.init_runtime())
    except Exception as exc:
        raise ContractError(
            "RKNN simulator runtime initialization failed. Run this step with "
            "the host RKNN Toolkit2 environment; the target-board runtime is "
            "not a substitute for host conversion."
        ) from exc
    for observation in observations:
        try:
            result = rknn.inference(inputs=[observation], data_format=["nchw"])
        except Exception as exc:
            raise ContractError(f"RKNN simulator inference failed: {exc}") from exc
        if result is None or len(result) != 1:
            raise ContractError(f"RKNN simulator must return one action output, got {result}")
        value = np.asarray(result[0], dtype=np.float32)
        if value.size != ACTION_SHAPE[0] * ACTION_SHAPE[1]:
            raise ContractError(f"RKNN action output has {value.size} values, expected 12")
        value = value.reshape(ACTION_SHAPE)
        if not np.isfinite(value).all():
            raise ContractError("RKNN simulator returned non-finite actions")
        outputs.append(value)
    return tuple(outputs)


def _write_metadata(path: Path, values: Mapping[str, Any]) -> None:
    temporary = path.with_name(f".{path.name}.tmp")
    yaml_compatible_write(temporary, values)
    os.replace(temporary, path)


def _prepare_reference(npz_path: Path, csv_path: Path, *, skip_csv: bool, write_outputs: bool) -> Mapping[str, Any]:
    reference = load_reference_npz(npz_path)
    if skip_csv:
        csv_hash = ""
    elif csv_path.is_file():
        loaded = load_reference_csv(csv_path, source_sha256=reference.source_sha256)
        np.testing.assert_allclose(loaded.q_ref, reference.q_ref, rtol=0.0, atol=1e-6)
        np.testing.assert_allclose(loaded.dq_ref, reference.dq_ref, rtol=0.0, atol=1e-6)
        np.testing.assert_allclose(loaded.quat_ref_wxyz, reference.quat_ref_wxyz, rtol=0.0, atol=1e-6)
        np.testing.assert_allclose(loaded.time, reference.time, rtol=0.0, atol=2e-6)
        csv_hash = sha256_file(csv_path)
    elif write_outputs:
        csv_path.parent.mkdir(parents=True, exist_ok=True)
        write_reference_csv(reference, csv_path)
        csv_hash = sha256_file(csv_path)
    else:
        with tempfile.TemporaryDirectory(prefix="flip_reference_") as directory:
            temporary_csv = Path(directory) / "reference.csv"
            write_reference_csv(reference, temporary_csv)
            csv_hash = sha256_file(temporary_csv)
    return {
        "reference": reference,
        "source_npz_sha256": reference.source_sha256,
        "reference_csv_sha256": csv_hash,
    }


def _build_metadata(
    *,
    onnx_path: Path,
    npz_path: Path,
    csv_path: Path,
    action_path: Path,
    rknn_path: Path,
    toolkit_version: str,
    parity: Mapping[str, float],
    source_contract: Mapping[str, Any],
    direction: str,
) -> Dict[str, Any]:
    return {
        "contract_version": 1,
        "policy_name": f"ri4438_{direction}flip_tracking",
        "direction": direction,
        "framework": "tracking_rknn",
        "source_onnx": onnx_path.name,
        "action_only_onnx": action_path.name,
        "rknn_model": rknn_path.name,
        "reference_npz": npz_path.name,
        "reference_csv": csv_path.name,
        "source_onnx_sha256": sha256_file(onnx_path),
        "action_only_onnx_sha256": sha256_file(action_path),
        "rknn_sha256": sha256_file(rknn_path),
        "source_npz_sha256": source_contract["source_npz_sha256"],
        "reference_csv_sha256": source_contract["reference_csv_sha256"],
        "source_inputs": {name: {"dtype": value.dtype, "shape": list(value.shape)} for name, value in source_contract["onnx"]["inputs"].items()},
        "source_outputs": {name: {"dtype": value.dtype, "shape": list(value.shape)} for name, value in source_contract["onnx"]["outputs"].items()},
        "action_input_name": OBS_INPUT_NAME,
        "action_input_shape": list(OBS_SHAPE),
        "action_output_name": "actions",
        "action_output_shape": list(ACTION_SHAPE),
        "reference_frame_count": source_contract["reference"].frame_count,
        "reference_dt_seconds": FRAME_DT_SECONDS,
        "policy_hz": POLICY_HZ,
        "quaternion_order": QUATERNION_ORDER,
        "reference_body_index": 0,
        "joint_order": list(JOINT_ORDER),
        "default_joint_position": list(DEFAULT_JOINT_POSITION),
        "action_scale": list(ACTION_SCALE),
        "kp": 32.5065,
        "kd": 2.0694,
        "torque_limit_nm": 10.0,
        "onnx_rknn_parity": dict(parity),
        "rknn_toolkit_version": toolkit_version,
        "board_runtime_verified": False,
    }


def main() -> int:
    args = parse_args()
    action_path: Path | None = None
    try:
        if args.max_abs_tolerance <= 0.0 or args.mean_abs_tolerance <= 0.0:
            raise ContractError("parity tolerances must be positive")
        onnx_path, npz_path, csv_path, action_path, rknn_path, metadata_path = _validate_output_paths(args)
        if not onnx_path.is_file() or not npz_path.is_file():
            missing = [str(path) for path in (onnx_path, npz_path) if not path.is_file()]
            raise ContractError("missing input artifact(s): " + ", ".join(missing))
        source_onnx = validate_source_onnx(onnx_path, run_checker=not args.skip_checker)
        dependencies = graph_input_dependencies(source_onnx["model"], ["actions"])
        if dependencies != (OBS_INPUT_NAME,):
            raise ContractError(f"source actions must depend only on obs, got {dependencies}")
        reference_info = _prepare_reference(
            npz_path,
            csv_path,
            skip_csv=args.skip_reference_csv,
            write_outputs=not args.validate_only and not args.dry_run,
        )
        observations = deterministic_observations()
        source_outputs = () if args.skip_cpu_parity else run_onnx_actions(onnx_path, observations)

        if args.dry_run:
            print(f"DRY-RUN: source ONNX {onnx_path}")
            print(f"DRY-RUN: source actions dependencies: {dependencies}")
            print(
                f"DRY-RUN: reference frames={reference_info['reference'].frame_count}, "
                f"dt={FRAME_DT_SECONDS}, quaternion={QUATERNION_ORDER}"
            )
            print(f"DRY-RUN: would write action-only ONNX {action_path}")
            print(f"DRY-RUN: would write RKNN {rknn_path}")
            print(f"DRY-RUN: would write metadata {metadata_path}")
            return 0

        temporary_parent = str(action_path.parent) if action_path.parent.is_dir() else None
        with tempfile.TemporaryDirectory(prefix="flip_action_", dir=temporary_parent) as directory:
            temporary_action = Path(directory) / action_path.name
            extract_action_only_onnx(onnx_path, temporary_action)
            action_outputs = () if args.skip_cpu_parity else run_onnx_actions(temporary_action, observations)
            if not args.skip_cpu_parity:
                action_parity = compare_action_outputs(source_outputs, action_outputs)
                if action_parity["max_abs_error"] > 2e-6 or action_parity["mean_abs_error"] > 1e-6:
                    raise ContractError(f"action-only ONNX parity failed: {action_parity}")
            if args.validate_only:
                print(f"Validated source actions dependencies: {dependencies}")
                print("Validated action-only ONNX contract and extraction")
                if not args.skip_cpu_parity:
                    print(f"ONNX action parity: max_abs_error={action_parity['max_abs_error']:.8g}, mean_abs_error={action_parity['mean_abs_error']:.8g}")
                return 0
            action_path.parent.mkdir(parents=True, exist_ok=True)
            os.replace(temporary_action, action_path)

        rknn_class, toolkit_version = _load_rknn_class()
        rknn_path.parent.mkdir(parents=True, exist_ok=True)
        temporary_rknn = rknn_path.with_name(f".{rknn_path.name}.tmp")
        if temporary_rknn.exists():
            temporary_rknn.unlink()
        rknn = rknn_class(verbose=False)
        try:
            _require_success("rknn.config", rknn.config(target_platform=args.target))
            _require_success(
                "rknn.load_onnx",
                rknn.load_onnx(model=str(action_path), inputs=[OBS_INPUT_NAME], input_size_list=[list(OBS_SHAPE)]),
            )
            _require_success("rknn.build", rknn.build(do_quantization=False))
            _require_success("rknn.export_rknn", rknn.export_rknn(str(temporary_rknn)))
            simulator_outputs = _rknn_simulator_outputs(rknn, observations)
        finally:
            rknn.release()
        if not temporary_rknn.is_file() or temporary_rknn.stat().st_size == 0:
            raise ContractError("RKNN export did not create a non-empty artifact")
        onnx_outputs = run_onnx_actions(action_path, observations)
        parity = compare_action_outputs(onnx_outputs, simulator_outputs)
        if parity["max_abs_error"] > args.max_abs_tolerance or parity["mean_abs_error"] > args.mean_abs_tolerance:
            temporary_rknn.unlink(missing_ok=True)
            raise ContractError(f"RKNN simulator parity failed: {parity}")
        os.replace(temporary_rknn, rknn_path)
        metadata = _build_metadata(
            onnx_path=onnx_path,
            npz_path=npz_path,
            csv_path=csv_path,
            action_path=action_path,
            rknn_path=rknn_path,
            toolkit_version=toolkit_version,
            parity=parity,
            source_contract={"onnx": source_onnx, **reference_info},
            direction=args.direction,
        )
        _write_metadata(metadata_path, metadata)
        print(f"Validated source actions dependencies: {dependencies}")
        if not args.skip_cpu_parity:
            print(f"ONNX action parity: max_abs_error={action_parity['max_abs_error']:.8g}, mean_abs_error={action_parity['mean_abs_error']:.8g}")
        print(f"RKNN simulator parity: max_abs_error={parity['max_abs_error']:.8g}, mean_abs_error={parity['mean_abs_error']:.8g}")
        print(f"Published RKNN: {rknn_path}")
        print(f"Published metadata: {metadata_path}")
        print(f"Cleaned intermediate action-only ONNX: {action_path}")
        print("Board runtime verification remains required on the RK3588 target")
        return 0
    except ContractError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print("ERROR: interrupted", file=sys.stderr)
        return 130
    finally:
        if action_path is not None and not args.dry_run:
            action_path.unlink(missing_ok=True)


if __name__ == "__main__":
    sys.exit(main())

