#!/usr/bin/env python3
"""Convert every RI-4530 ONNX policy artifact to an RK3588 RKNN model."""

from __future__ import annotations

import argparse
import csv
import hashlib
import importlib
import json
import math
import platform
from pathlib import Path
import tempfile
from typing import Mapping

import numpy as np
import onnx


ROOT = Path(__file__).resolve().parents[3]
POLICY_ROOT = ROOT / "robot" / "ri_4530" / "policy"
MANIFEST_PATH = POLICY_ROOT / ".rknn_conversion_manifest.json"
POSTURE_RKNN_KEYS = {
    "robot/ri_4530/policy/locomotion/handstand/policy.rknn",
    "robot/ri_4530/policy/locomotion/inverted/policy.rknn",
}
FLIP_FRAME_DT_SECONDS = 0.02
FLIP_POLICY_HZ = 50.0
FLIP_JOINT_ORDER = (
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
)
FLIP_CSV_HEADER = (
    "frame", "time",
    *(f"q_ref_{index}" for index in range(12)),
    *(f"dq_ref_{index}" for index in range(12)),
    "quat_w", "quat_x", "quat_y", "quat_z",
)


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


def _physical_platform() -> str:
    """Detect the physical SoC without honoring environment overrides."""
    identity = platform.release().lower()
    for path in (Path("/proc/device-tree/model"),
                 Path("/proc/device-tree/compatible")):
        try:
            identity += " " + path.read_bytes().replace(b"\0", b" ").decode(
                "utf-8", errors="ignore"
            ).lower()
        except OSError:
            pass
    if "rk3588" in identity or "rockchip" in identity:
        return "rk3588"
    if "orin" in identity or "tegra234" in identity or "tegra-234" in identity:
        return "orin"
    return "generic"


def _require_rk3588_host() -> None:
    """Reject conversion anywhere except the physical RK3588 deployment board."""
    detected = _physical_platform()
    if detected != "rk3588":
        raise RuntimeError(
            "ONNX-to-RKNN conversion must run on the physical RK3588 board; "
            f"detected {detected}"
        )


def _conversion_matches(source_path: Path, rknn_path: Path, target: str,
                        models: dict[str, dict[str, str]]) -> bool:
    """Return whether the source, RKNN artifact, and target match the record."""
    if not rknn_path.is_file() or rknn_path.stat().st_size == 0:
        return False
    record = models.get(_manifest_key(rknn_path))
    if record is None:
        return False
    matches = (
        record.get("source_sha256") == _sha256(source_path)
        and record.get("rknn_sha256") == _sha256(rknn_path)
        and record.get("target") == target
    )
    if _manifest_key(rknn_path) in POSTURE_RKNN_KEYS:
        matches = matches and record.get("conversion_host") == "rk3588"
    return matches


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


def _fixed_shape(value: onnx.ValueInfoProto, role: str) -> tuple[int, ...]:
    """Return a static ONNX tensor shape and reject dynamic dimensions.

    Args:
        value: ONNX graph input or output metadata.
        role: Human-readable tensor role used in error messages.

    Returns:
        The fixed tensor dimensions.

    Raises:
        ValueError: The value is not a float32 tensor with static dimensions.
    """
    tensor = value.type.tensor_type
    if tensor.elem_type != onnx.TensorProto.FLOAT:
        raise ValueError(f"Flip {role} {value.name!r} must use float32")
    dimensions: list[int] = []
    for dimension in tensor.shape.dim:
        if dimension.dim_value <= 0:
            raise ValueError(f"Flip {role} {value.name!r} must have a fixed shape")
        dimensions.append(int(dimension.dim_value))
    return tuple(dimensions)


def _validate_flip_source(model_path: Path) -> None:
    """Validate the complete Flip ONNX contract before graph extraction.

    Args:
        model_path: Complete Tracking ONNX containing actions and references.

    Raises:
        ValueError: Any required tensor is missing or has the wrong shape.
    """
    model = onnx.load(str(model_path), load_external_data=True)
    onnx.checker.check_model(model)
    inputs = {value.name: _fixed_shape(value, "input") for value in model.graph.input}
    outputs = {value.name: _fixed_shape(value, "output") for value in model.graph.output}
    expected_inputs = {"obs": (1, 69), "time_step": (1, 1)}
    for name, shape in expected_inputs.items():
        if inputs.get(name) != shape:
            raise ValueError(
                f"Flip input {name!r} must have shape {shape}, got {inputs.get(name)}"
            )
    expected_outputs = {
        "actions": (1, 12),
        "joint_pos": (1, 12),
        "joint_vel": (1, 12),
    }
    for name, shape in expected_outputs.items():
        if outputs.get(name) != shape:
            raise ValueError(
                f"Flip output {name!r} must have shape {shape}, got {outputs.get(name)}"
            )
    quaternion_shape = outputs.get("body_quat_w")
    if (quaternion_shape is None or len(quaternion_shape) != 3
            or quaternion_shape[0] != 1 or quaternion_shape[1] < 1
            or quaternion_shape[2] != 4):
        raise ValueError(
            "Flip output 'body_quat_w' must have shape [1,bodies>=1,4], "
            f"got {quaternion_shape}"
        )


def _extract_flip_action_graph(source_path: Path, output_path: Path) -> None:
    """Extract and validate the Flip ``obs -> actions`` deployment graph.

    Args:
        source_path: Complete Tracking ONNX source.
        output_path: Temporary action-only ONNX destination.

    Raises:
        ValueError: The extracted graph does not match ``[1,69] -> [1,12]``.
    """
    _validate_flip_source(source_path)
    onnx.utils.extract_model(
        str(source_path), str(output_path),
        input_names=["obs"], output_names=["actions"],
    )
    model = onnx.load(str(output_path), load_external_data=True)
    onnx.checker.check_model(model)
    inputs = {value.name: _fixed_shape(value, "action input")
              for value in model.graph.input}
    outputs = {value.name: _fixed_shape(value, "action output")
               for value in model.graph.output}
    if inputs != {"obs": (1, 69)} or outputs != {"actions": (1, 12)}:
        raise ValueError(
            f"extracted Flip graph contract is {inputs} -> {outputs}, "
            "expected {'obs': (1, 69)} -> {'actions': (1, 12)}"
        )


def _npz_scalar_text(value: np.ndarray, name: str) -> str:
    """Return one scalar NPZ field as text.

    Args:
        value: Loaded NPZ value.
        name: Field name used in diagnostics.

    Returns:
        Scalar string value.

    Raises:
        ValueError: The field is not scalar.
    """
    array = np.asarray(value)
    if array.ndim != 0:
        raise ValueError(f"Flip NPZ field {name!r} must be scalar, got {array.shape}")
    return str(array.item())


def _load_flip_reference(npz_path: Path) -> tuple[np.ndarray, ...]:
    """Load and validate one Flip reference NPZ.

    Args:
        npz_path: Reference source containing joint and base-body trajectories.

    Returns:
        Joint position, joint velocity, base quaternion, and time arrays.

    Raises:
        ValueError: A required field, shape, ordering, or sample rate is invalid.
    """
    with np.load(npz_path, allow_pickle=False) as data:
        for field in ("joint_pos", "joint_vel", "body_quat_w", "time"):
            if field not in data:
                raise ValueError(f"Flip NPZ is missing required field {field!r}")
        joint_pos = np.asarray(data["joint_pos"], dtype=np.float32)
        joint_vel = np.asarray(data["joint_vel"], dtype=np.float32)
        body_quat = np.asarray(data["body_quat_w"], dtype=np.float32)
        time = np.asarray(data["time"], dtype=np.float32)
        if "quaternion_order" in data:
            order = _npz_scalar_text(data["quaternion_order"], "quaternion_order")
            if order.lower() != "wxyz":
                raise ValueError(f"Flip quaternion_order must be 'wxyz', got {order!r}")
        if "joint_names" in data:
            names = tuple(str(item) for item in np.asarray(data["joint_names"]).tolist())
            if names != FLIP_JOINT_ORDER:
                raise ValueError("Flip joint_names do not match the deployment order")
        if "fps" in data:
            fps = float(np.asarray(data["fps"]).reshape(-1)[0])
            if not math.isclose(fps, FLIP_POLICY_HZ, rel_tol=0.0, abs_tol=1.0e-5):
                raise ValueError(f"Flip fps must be {FLIP_POLICY_HZ}, got {fps}")

    frame_count = joint_pos.shape[0] if joint_pos.ndim == 2 else 0
    if frame_count == 0 or joint_pos.shape != (frame_count, 12):
        raise ValueError(f"Flip joint_pos must have shape (frames,12), got {joint_pos.shape}")
    if joint_vel.shape != (frame_count, 12):
        raise ValueError(f"Flip joint_vel must have shape ({frame_count},12), got {joint_vel.shape}")
    if body_quat.ndim != 3 or body_quat.shape[0] != frame_count \
            or body_quat.shape[1] < 1 or body_quat.shape[2] != 4:
        raise ValueError(
            "Flip body_quat_w must have shape (frames,bodies>=1,4), "
            f"got {body_quat.shape}"
        )
    if time.shape != (frame_count,):
        raise ValueError(f"Flip time must have shape ({frame_count},), got {time.shape}")
    arrays = (joint_pos, joint_vel, body_quat[:, 0, :], time)
    if not all(np.isfinite(array).all() for array in arrays):
        raise ValueError("Flip reference contains non-finite values")
    expected_time = np.arange(frame_count, dtype=np.float32) * FLIP_FRAME_DT_SECONDS
    if not np.allclose(time, expected_time, rtol=0.0, atol=2.0e-6):
        raise ValueError("Flip time must start at zero and advance in 0.02 second steps")
    quaternion_norms = np.linalg.norm(arrays[2], axis=1)
    if np.any(quaternion_norms < 1.0e-8):
        raise ValueError("Flip reference contains a zero-length base quaternion")
    return arrays


def _write_flip_reference(npz_path: Path, csv_path: Path) -> None:
    """Generate the runtime Flip CSV atomically from a validated NPZ.

    Args:
        npz_path: Validated reference source.
        csv_path: Runtime CSV destination.

    Returns:
        None.
    """
    joint_pos, joint_vel, body_quat, time = _load_flip_reference(npz_path)
    temporary = csv_path.with_name(f".{csv_path.name}.tmp")
    with temporary.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(FLIP_CSV_HEADER)
        for frame in range(joint_pos.shape[0]):
            values = (
                [frame, format(float(time[frame]), ".9g")]
                + [format(float(value), ".9g") for value in joint_pos[frame]]
                + [format(float(value), ".9g") for value in joint_vel[frame]]
                + [format(float(value), ".9g") for value in body_quat[frame]]
            )
            writer.writerow(values)
    if csv_path.is_file() and _sha256(temporary) == _sha256(csv_path):
        temporary.unlink()
    else:
        temporary.replace(csv_path)


def _convert(onnx_path: Path, rknn_path: Path, target: str, force: bool,
             models: dict[str, dict[str, str]], source_path: Path | None = None) -> None:
    """Convert one fixed-shape ONNX graph to a non-quantized RKNN artifact."""
    _require_rk3588_host()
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
        "conversion_host": "rk3588",
        "source": _display_path(identity_source).as_posix(),
        "source_sha256": _sha256(identity_source),
        "target": target,
    }
    _write_manifest(models)
    print(f"OK: {_display_path(onnx_path)} -> {_display_path(rknn_path)}")


def _convert_flip(direction: str, target: str, force: bool,
                  models: dict[str, dict[str, str]]) -> None:
    """Convert one Flip policy without retaining its intermediate ONNX graph."""
    flip_root = POLICY_ROOT / "flips"
    source = flip_root / f"{direction}flip.onnx"
    stale_action_graph = flip_root / f"{direction}flip_action.onnx"
    npz_path = flip_root / "npz" / f"ri4438_{direction}flip.npz"
    csv_path = flip_root / f"{direction}flip_reference.csv"
    rknn_path = flip_root / f"{direction}flip.rknn"
    stale_action_graph.unlink(missing_ok=True)
    _write_flip_reference(npz_path, csv_path)
    if not force and _conversion_matches(source, rknn_path, target, models):
        print(f"SKIP matched: {_display_path(source)} -> {_display_path(rknn_path)}")
        return
    with tempfile.TemporaryDirectory(prefix=f"{direction}flip_action_") as directory:
        action_graph = Path(directory) / f"{direction}flip_action.onnx"
        _extract_flip_action_graph(source, action_graph)
        _convert(action_graph, rknn_path, target, force, models, source_path=source)


def _ordinary_policies() -> Mapping[str, tuple[Path, Path]]:
    """Return named non-Flip policy source and destination pairs."""
    relative_models = {
        "get_up": "get_up/policy.onnx",
        "handstand": "locomotion/handstand/policy.onnx",
        "inverted": "locomotion/inverted/policy.onnx",
        "trot": "locomotion/trot/policy.onnx",
        "vision": "locomotion/vision/policy.onnx",
        "roll_left": "rolls/left.onnx",
        "roll_right": "rolls/right.onnx",
    }
    return {
        name: (POLICY_ROOT / relative,
               (POLICY_ROOT / relative).with_suffix(".rknn"))
        for name, relative in relative_models.items()
    }


def main() -> int:
    """Parse command-line options and convert every installed policy."""
    parser = argparse.ArgumentParser()
    parser.add_argument("--target", default="rk3588", choices=("rk3588", "rk3588s"))
    parser.add_argument("--force", action="store_true")
    model_names = tuple(_ordinary_policies()) + tuple(
        f"flip_{direction}" for direction in ("back", "front", "left", "right")
    )
    parser.add_argument(
        "--model", action="append", choices=model_names,
        help="convert only the named model; repeat for multiple models",
    )
    args = parser.parse_args()
    selected = set(args.model or model_names)
    models = _load_manifest()
    for name, (source, destination) in _ordinary_policies().items():
        if name not in selected:
            continue
        if not source.is_file():
            raise FileNotFoundError(source)
        _convert(source, destination, args.target, args.force, models)
    for direction in ("back", "front", "left", "right"):
        if f"flip_{direction}" not in selected:
            continue
        _convert_flip(direction, args.target, args.force, models)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
