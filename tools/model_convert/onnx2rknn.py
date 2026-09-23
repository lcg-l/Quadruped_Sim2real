#!/usr/bin/env python3
"""Validate and convert the pinned RI-4438 HIM ONNX policy to RKNN."""

from __future__ import annotations

import argparse
import importlib
from importlib import metadata as importlib_metadata
import os
from pathlib import Path
import re
import sys
import tempfile
from typing import Any, Dict, Mapping, Tuple

from model_contract import (
    EXPECTED_INPUT_NAME,
    EXPECTED_INPUT_SHAPE,
    EXPECTED_ONNX_SHA256,
    ContractError,
    build_metadata,
    compare_outputs,
    golden_inputs,
    prepare_rknn_compatible_onnx,
    print_contract,
    run_onnx_inference,
    sha256_file,
    validate_embedded_onnx_metadata,
    validate_golden_outputs,
    validate_metadata,
    validate_onnx,
    validate_policy_config,
    write_metadata,
)


SCRIPT_DIR = Path(__file__).resolve().parent
REPOSITORY_ROOT = SCRIPT_DIR.parents[1]
POLICY_DIRECTORY = (REPOSITORY_ROOT / "policy" / "himloco").resolve()
DEFAULT_ONNX = POLICY_DIRECTORY / "policy.onnx"
DEFAULT_COMPATIBLE_ONNX = POLICY_DIRECTORY / "policy_compatible.onnx"
DEFAULT_RKNN = POLICY_DIRECTORY / "policy.rknn"
DEFAULT_METADATA = POLICY_DIRECTORY / "metadata.yaml"
DEFAULT_CONFIG = POLICY_DIRECTORY / "config.yaml"
DEFAULT_GOLDEN = SCRIPT_DIR / "golden" / "himloco_golden.json"
DEFAULT_MAX_ABS_TOLERANCE = 0.02
DEFAULT_MEAN_ABS_TOLERANCE = 0.01
COMPATIBILITY_MAX_ABS_TOLERANCE = 2.0e-6
COMPATIBILITY_MEAN_ABS_TOLERANCE = 1.0e-6
BUNDLED_RUNTIME_VERSION = "1.6.0"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Validate the pinned HIM policy and convert it with RKNN Toolkit2. "
            "Conversion includes ONNX compatibility and simulator parity checks."
        )
    )
    parser.add_argument("--onnx", default=str(DEFAULT_ONNX), help="source ONNX")
    parser.add_argument(
        "--compatible-onnx",
        default=str(DEFAULT_COMPATIBLE_ONNX),
        help="persisted compatibility ONNX output",
    )
    parser.add_argument("--rknn", default=str(DEFAULT_RKNN), help="RKNN output")
    parser.add_argument(
        "--metadata", default=str(DEFAULT_METADATA), help="generated metadata YAML"
    )
    parser.add_argument(
        "--config", default=str(DEFAULT_CONFIG), help="reviewed policy config YAML"
    )
    parser.add_argument(
        "--target", default="rk3588", choices=("rk3588", "rk3588s")
    )
    parser.add_argument(
        "--force", action="store_true", help="atomically replace an existing RKNN"
    )
    parser.add_argument(
        "--allow-output-outside-policy",
        action="store_true",
        help="allow an explicit RKNN output outside policy/himloco",
    )
    parser.add_argument(
        "--skip-checker",
        action="store_true",
        help="skip onnx.checker only; ABI and CPU inference checks still run",
    )
    parser.add_argument(
        "--validate-only",
        action="store_true",
        help="run ONNX/config/CPU checks without loading RKNN Toolkit",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="print resolved paths and checks without writing model artifacts",
    )
    parser.add_argument(
        "--max-abs-tolerance",
        type=float,
        default=DEFAULT_MAX_ABS_TOLERANCE,
        help="maximum allowed ONNX/RKNN absolute error",
    )
    parser.add_argument(
        "--mean-abs-tolerance",
        type=float,
        default=DEFAULT_MEAN_ABS_TOLERANCE,
        help="maximum allowed mean ONNX/RKNN absolute error",
    )
    return parser.parse_args()


def _resolve(path: str) -> Path:
    candidate = Path(path).expanduser()
    if not candidate.is_absolute():
        candidate = Path.cwd() / candidate
    return candidate.resolve(strict=False)


def _is_within(path: Path, directory: Path) -> bool:
    try:
        path.relative_to(directory)
        return True
    except ValueError:
        return False


def _validate_paths(
    args: argparse.Namespace,
) -> Tuple[Path, Path, Path, Path, Path]:
    onnx_path = _resolve(args.onnx)
    compatibility_onnx_path = _resolve(args.compatible_onnx)
    rknn_path = _resolve(args.rknn)
    metadata_path = _resolve(args.metadata)
    config_path = _resolve(args.config)
    if onnx_path.suffix != ".onnx":
        raise ContractError(f"source model must use .onnx: {onnx_path}")
    if compatibility_onnx_path.suffix != ".onnx":
        raise ContractError(
            f"compatibility model must use .onnx: {compatibility_onnx_path}"
        )
    if rknn_path.suffix != ".rknn":
        raise ContractError(f"runtime model must use .rknn: {rknn_path}")
    if metadata_path.suffix not in {".yaml", ".yml"}:
        raise ContractError(f"metadata must be YAML: {metadata_path}")
    if len({onnx_path, compatibility_onnx_path, rknn_path, metadata_path}) != 4:
        raise ContractError("source ONNX, compatibility ONNX, RKNN, and metadata paths must be different")
    if not args.allow_output_outside_policy and not _is_within(
        rknn_path, POLICY_DIRECTORY
    ):
        raise ContractError(
            f"RKNN output must stay under {POLICY_DIRECTORY}; pass "
            "--allow-output-outside-policy for an intentional test artifact"
        )
    if _is_within(rknn_path, SCRIPT_DIR):
        raise ContractError("RKNN output must not be written inside converter tools")
    if (
        compatibility_onnx_path.is_symlink()
        or rknn_path.is_symlink()
        or metadata_path.is_symlink()
    ):
        raise ContractError(
            "compatibility ONNX, RKNN, and metadata outputs must not be symbolic links"
        )
    if compatibility_onnx_path.exists() and not compatibility_onnx_path.is_file():
        raise ContractError(
            "compatibility ONNX output is not a regular file: "
            f"{compatibility_onnx_path}"
        )
    if rknn_path.exists() and not rknn_path.is_file():
        raise ContractError(f"RKNN output is not a regular file: {rknn_path}")
    if (
        rknn_path.exists()
        and not args.force
        and not args.validate_only
        and not args.dry_run
    ):
        raise ContractError(
            f"RKNN output already exists: {rknn_path}; pass --force to replace it"
        )
    if (
        compatibility_onnx_path.exists()
        and not args.force
        and not args.validate_only
        and not args.dry_run
    ):
        raise ContractError(
            "compatibility ONNX output already exists: "
            f"{compatibility_onnx_path}; pass --force to replace it"
        )
    return (
        onnx_path,
        compatibility_onnx_path,
        rknn_path,
        metadata_path,
        config_path,
    )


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
        rknn_class = getattr(module, "RKNN")
    except (AttributeError, ImportError, ModuleNotFoundError) as exc:
        raise ContractError(
            "RKNN Toolkit2 is unavailable. Use the x86 conversion wheel; the "
            "repository's ARM64 librknnrt is runtime-only."
        ) from exc
    version = _toolkit_version(module)
    if not re.fullmatch(r"1\.6\.0(?:[+-].+)?", version):
        print(
            f"WARNING: converter version {version} differs from the bundled "
            f"RKNN runtime {BUNDLED_RUNTIME_VERSION} baseline",
            file=sys.stderr,
        )
    return rknn_class, version


def _require_success(stage: str, return_code: Any) -> None:
    if int(return_code) != 0:
        raise ContractError(f"{stage} failed with return code {return_code}")


def _rknn_simulator_outputs(rknn: Any, inputs: Mapping[str, Any]) -> Dict[str, Any]:
    import numpy as np  # type: ignore

    _require_success("rknn.init_runtime(simulator)", rknn.init_runtime())
    result: Dict[str, Any] = {}
    for name, value in inputs.items():
        outputs = rknn.inference(inputs=[value], data_format=["nchw"])
        if outputs is None or len(outputs) != 1:
            raise ContractError(
                f"RKNN simulator case {name!r} did not return one output"
            )
        output = np.asarray(outputs[0], dtype=np.float32).reshape(EXPECTED_INPUT_SHAPE[0], 12)
        result[name] = output
    return result


def _validate_compiled_io_contract(rknn_path: Path) -> Mapping[str, str]:
    """Read Toolkit2's embedded I/O descriptors from the compiled artifact."""

    payload = rknn_path.read_bytes()
    expected = {
        "rknn_input_dtype": b'{"obs_history": {"dtype": "float16"',
        "rknn_output_dtype": b'{"actions": {"dtype": "float16"',
    }
    missing = [name for name, marker in expected.items() if marker not in payload]
    if missing:
        raise ContractError(
            "compiled RKNN does not expose the expected float16 I/O contract: "
            + ", ".join(missing)
        )
    return {name: "float16" for name in expected}


def _convert(
    args: argparse.Namespace,
    onnx_path: Path,
    compatibility_onnx_path: Path,
    rknn_path: Path,
    metadata_path: Path,
    contract: Any,
) -> Tuple[Mapping[str, Any], Mapping[str, Any]]:
    rknn_class, toolkit_version = _load_rknn_class()
    rknn_path.parent.mkdir(parents=True, exist_ok=True)
    metadata_path.parent.mkdir(parents=True, exist_ok=True)
    compatibility_onnx_path.parent.mkdir(parents=True, exist_ok=True)
    source_inputs = golden_inputs()
    source_outputs = run_onnx_inference(onnx_path, source_inputs)

    with tempfile.TemporaryDirectory(
        prefix=".himloco_rknn_", dir=str(compatibility_onnx_path.parent)
    ) as temporary_dir:
        compatibility_path = Path(temporary_dir) / "policy_compatible.onnx"
        conversion: Dict[str, Any] = dict(
            prepare_rknn_compatible_onnx(onnx_path, compatibility_path)
        )
        conversion["compatibility_onnx"] = compatibility_onnx_path.name
        compatibility_outputs = run_onnx_inference(
            compatibility_path, source_inputs
        )
        compatibility_stats = compare_outputs(
            source_outputs,
            compatibility_outputs,
            max_abs_tolerance=COMPATIBILITY_MAX_ABS_TOLERANCE,
            mean_abs_tolerance=COMPATIBILITY_MEAN_ABS_TOLERANCE,
        )
        conversion["onnx_compatibility_max_abs_error"] = compatibility_stats[
            "max_abs_error"
        ]
        conversion["toolkit_version"] = toolkit_version
        conversion["target"] = "rk3588" if args.target == "rk3588s" else args.target
        conversion["parity_max_abs_tolerance"] = args.max_abs_tolerance
        conversion["parity_mean_abs_tolerance"] = args.mean_abs_tolerance
        conversion["golden_vectors_sha256"] = sha256_file(DEFAULT_GOLDEN)

        descriptor, temporary_name = tempfile.mkstemp(
            prefix=f".{rknn_path.name}.", suffix=".tmp", dir=str(rknn_path.parent)
        )
        os.close(descriptor)
        temporary_rknn = Path(temporary_name)
        temporary_rknn.unlink()
        rknn = rknn_class(verbose=False)
        try:
            _require_success(
                "rknn.config",
                rknn.config(target_platform=conversion["target"]),
            )
            _require_success(
                "rknn.load_onnx",
                rknn.load_onnx(
                    model=str(compatibility_path),
                    inputs=[EXPECTED_INPUT_NAME],
                    input_size_list=[list(EXPECTED_INPUT_SHAPE)],
                ),
            )
            _require_success("rknn.build", rknn.build(do_quantization=False))
            _require_success("rknn.export_rknn", rknn.export_rknn(str(temporary_rknn)))
            conversion.update(_validate_compiled_io_contract(temporary_rknn))
            simulator_outputs = _rknn_simulator_outputs(rknn, source_inputs)
            parity = compare_outputs(
                source_outputs,
                simulator_outputs,
                max_abs_tolerance=args.max_abs_tolerance,
                mean_abs_tolerance=args.mean_abs_tolerance,
            )
        except Exception:
            if temporary_rknn.exists():
                temporary_rknn.unlink()
            raise
        finally:
            rknn.release()

        if not temporary_rknn.is_file() or temporary_rknn.stat().st_size == 0:
            raise ContractError("RKNN export did not create a non-empty artifact")

        metadata = build_metadata(
            onnx_path, temporary_rknn, contract, conversion, parity
        )
        metadata["rknn_model"] = rknn_path.name
        os.replace(temporary_rknn, rknn_path)
        os.replace(compatibility_path, compatibility_onnx_path)
        write_metadata(metadata_path, metadata)
        validate_metadata(metadata_path, onnx_path, rknn_path, contract)
        return conversion, parity


def main() -> int:
    args = parse_args()
    try:
        if args.max_abs_tolerance <= 0.0 or args.mean_abs_tolerance <= 0.0:
            raise ContractError("parity tolerances must be positive")
        (
            onnx_path,
            compatibility_onnx_path,
            rknn_path,
            metadata_path,
            config_path,
        ) = _validate_paths(args)
        if not onnx_path.is_file():
            raise ContractError(f"ONNX model not found: {onnx_path}")
        actual_sha = sha256_file(onnx_path)
        if actual_sha != EXPECTED_ONNX_SHA256:
            raise ContractError(
                f"unexpected HIM ONNX sha256 {actual_sha}; expected "
                f"{EXPECTED_ONNX_SHA256}"
            )

        if args.dry_run:
            print(f"DRY-RUN: validated source ONNX sha256 {actual_sha}")
            print(f"DRY-RUN: policy config {config_path}")
            print(f"DRY-RUN: would write compatibility ONNX {compatibility_onnx_path}")
            print(f"DRY-RUN: would write RKNN {rknn_path}")
            print(f"DRY-RUN: would write metadata {metadata_path}")
            print("DRY-RUN: would run ONNX checks, Toolkit2 build, and simulator parity")
            return 0

        contract = validate_onnx(onnx_path, run_checker=not args.skip_checker)
        print_contract(contract)
        validate_embedded_onnx_metadata(onnx_path)
        validate_policy_config(config_path)
        outputs = run_onnx_inference(onnx_path, golden_inputs())
        validate_golden_outputs(
            DEFAULT_GOLDEN, onnx_path, golden_inputs(), outputs
        )
        if len(outputs) != 4:
            raise ContractError("CPU smoke did not execute every golden case")
        print(f"Validated source ONNX sha256: {actual_sha}")
        print("Validated embedded training metadata and policy config")
        print("ONNX Runtime CPU smoke: 4/4 finite cases")

        if args.validate_only:
            if rknn_path.is_file() and metadata_path.is_file():
                validate_metadata(metadata_path, onnx_path, rknn_path, contract)
                print("Validated existing RKNN/metadata hash binding")
            print("Validation complete; RKNN conversion was not requested")
            return 0

        conversion, parity = _convert(
            args,
            onnx_path,
            compatibility_onnx_path,
            rknn_path,
            metadata_path,
            contract,
        )
        print(
            "ONNX opset compatibility parity: max_abs_error="
            f"{conversion['onnx_compatibility_max_abs_error']:.8g}"
        )
        print(
            "RKNN Toolkit simulator parity: "
            f"max_abs_error={parity['max_abs_error']:.8g}, "
            f"mean_abs_error={parity['mean_abs_error']:.8g}"
        )
        print(f"Published RKNN: {rknn_path} sha256={sha256_file(rknn_path)}")
        print(f"Published metadata: {metadata_path}")
        print("Board runtime verification remains required on the RK3588 target")
        return 0
    except ContractError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print("ERROR: interrupted", file=sys.stderr)
        return 130


if __name__ == "__main__":
    sys.exit(main())
