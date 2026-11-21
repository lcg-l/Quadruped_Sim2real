#!/usr/bin/env python3
"""Contracts and file helpers for the RI-4438 Flip Tracking policy.

This module deliberately has no dependency on the locomotion conversion tools in
``../locomotion``. It describes the source model, its action-only
deployment graph, and the reference frames consumed outside the RKNN graph.
"""

from __future__ import annotations

import csv
import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Iterable, Mapping, Sequence, Tuple

import numpy as np


FRAME_DT_SECONDS = 0.02
POLICY_HZ = 50.0
OBS_INPUT_NAME = "obs"
TIME_STEP_INPUT_NAME = "time_step"
ACTION_OUTPUT_NAME = "actions"
OBS_SHAPE = (1, 69)
TIME_STEP_SHAPE = (1, 1)
ACTION_SHAPE = (1, 12)
EXPECTED_REFERENCE_OUTPUTS = {
    "joint_pos": (1, 12),
    "joint_vel": (1, 12),
    "body_pos_w": (1, 13, 3),
    "body_quat_w": (1, 13, 4),
    "body_lin_vel_w": (1, 13, 3),
    "body_ang_vel_w": (1, 13, 3),
}
JOINT_ORDER = (
    "FL_hip_joint",
    "FL_thigh_joint",
    "FL_calf_joint",
    "FR_hip_joint",
    "FR_thigh_joint",
    "FR_calf_joint",
    "RL_hip_joint",
    "RL_thigh_joint",
    "RL_calf_joint",
    "RR_hip_joint",
    "RR_thigh_joint",
    "RR_calf_joint",
)
DEFAULT_JOINT_POSITION = (0.0, 0.9, -1.8) * 4
ACTION_SCALE = (0.25, 0.5, 0.5) * 4
QUATERNION_ORDER = "wxyz"
CSV_PREFIX = ("frame", "time")
CSV_REFERENCE_COLUMNS = (
    *(f"q_ref_{index}" for index in range(12)),
    *(f"dq_ref_{index}" for index in range(12)),
    "quat_w",
    "quat_x",
    "quat_y",
    "quat_z",
)
CSV_HEADER = CSV_PREFIX + CSV_REFERENCE_COLUMNS


class ContractError(RuntimeError):
    """Raised when a model or reference file violates the Flip contract."""


@dataclass(frozen=True)
class TensorContract:
    name: str
    dtype: str
    shape: Tuple[int, ...]


@dataclass(frozen=True)
class ReferenceData:
    q_ref: np.ndarray
    dq_ref: np.ndarray
    quat_ref_wxyz: np.ndarray
    time: np.ndarray
    source_sha256: str

    @property
    def frame_count(self) -> int:
        return int(self.q_ref.shape[0])


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _scalar_text(value: Any, name: str) -> str:
    array = np.asarray(value)
    if array.ndim != 0:
        raise ContractError(f"NPZ field {name!r} must be scalar, got {array.shape}")
    return str(array.item())


def _require_frame_array(data: Mapping[str, Any], name: str, width: int) -> np.ndarray:
    if name not in data:
        raise ContractError(f"NPZ is missing required field {name!r}")
    array = np.asarray(data[name])
    if array.ndim != 2 or array.shape[1] != width or array.shape[0] == 0:
        raise ContractError(f"NPZ field {name!r} has shape {array.shape}, expected (frames, {width})")
    if not np.issubdtype(array.dtype, np.number) or not np.isfinite(array).all():
        raise ContractError(f"NPZ field {name!r} must contain finite numeric values")
    return array.astype(np.float32, copy=True)


def _validate_reference_arrays(
    q_ref: np.ndarray,
    dq_ref: np.ndarray,
    quat_ref: np.ndarray,
    time: np.ndarray,
    *,
    source_sha256: str,
) -> ReferenceData:
    frame_count = q_ref.shape[0]
    if q_ref.shape != (frame_count, 12):
        raise ContractError(f"q_ref must have shape ({frame_count}, 12), got {q_ref.shape}")
    if dq_ref.shape != (frame_count, 12):
        raise ContractError(f"dq_ref must have shape ({frame_count}, 12), got {dq_ref.shape}")
    if quat_ref.shape != (frame_count, 4):
        raise ContractError(
            f"base body quaternion must have shape ({frame_count}, 4), got {quat_ref.shape}"
        )
    if time.shape != (frame_count,):
        raise ContractError(f"time must have shape ({frame_count},), got {time.shape}")
    for name, array in (("joint_pos", q_ref), ("joint_vel", dq_ref), ("body_quat_w", quat_ref), ("time", time)):
        if not np.isfinite(array).all():
            raise ContractError(f"{name} contains non-finite values")
    expected_time = np.arange(frame_count, dtype=np.float32) * FRAME_DT_SECONDS
    if not np.allclose(time, expected_time, atol=2e-6, rtol=0.0):
        final_time = float(expected_time[-1])
        raise ContractError(
            f"reference time must be 0..{final_time:.2f} seconds at 0.02 second intervals"
        )
    norms = np.linalg.norm(quat_ref, axis=1)
    if np.any(norms < 1e-8):
        raise ContractError("body_quat_w[:, 0] contains a zero-length quaternion")
    return ReferenceData(q_ref, dq_ref, quat_ref, time, source_sha256)


def load_reference_npz(path: Path) -> ReferenceData:
    path = Path(path).expanduser().resolve()
    if not path.is_file():
        raise ContractError(f"reference NPZ not found: {path}")
    try:
        with np.load(path, allow_pickle=False) as data:
            q_ref = _require_frame_array(data, "joint_pos", 12)
            dq_ref = _require_frame_array(data, "joint_vel", 12)
            body_quat = np.asarray(data.get("body_quat_w"))
            if body_quat.ndim != 3 or body_quat.shape[1:] != (13, 4) or body_quat.shape[0] == 0:
                raise ContractError(
                    f"NPZ field 'body_quat_w' has shape {body_quat.shape}, expected (frames, 13, 4)"
                )
            if not np.issubdtype(body_quat.dtype, np.number) or not np.isfinite(body_quat).all():
                raise ContractError("NPZ field 'body_quat_w' must contain finite numeric values")
            body_quat = body_quat.astype(np.float32, copy=True)
            if "time" not in data:
                raise ContractError("NPZ is missing required field 'time'")
            time = np.asarray(data["time"], dtype=np.float32)
            quaternion_order = _scalar_text(data.get("quaternion_order", ""), "quaternion_order")
            if quaternion_order.lower() != QUATERNION_ORDER:
                raise ContractError(
                    f"NPZ quaternion_order must be {QUATERNION_ORDER!r}, got {quaternion_order!r}"
                )
            if "joint_names" in data:
                names = tuple(str(item) for item in np.asarray(data["joint_names"]).tolist())
                if names != JOINT_ORDER:
                    raise ContractError("NPZ joint_names do not match the Flip deployment order")
            if "fps" in data:
                fps = float(np.asarray(data["fps"]).reshape(-1)[0])
                if not math.isclose(fps, POLICY_HZ, rel_tol=0.0, abs_tol=1e-5):
                    raise ContractError(f"NPZ fps must be {POLICY_HZ}, got {fps}")
    except ContractError:
        raise
    except (OSError, ValueError, KeyError) as exc:
        raise ContractError(f"failed to read reference NPZ {path}: {exc}") from exc
    return _validate_reference_arrays(
        q_ref,
        dq_ref,
        body_quat[:, 0, :],
        time,
        source_sha256=sha256_file(path),
    )


def _float_text(value: float) -> str:
    return format(float(value), ".9g")


def write_reference_csv(reference: ReferenceData, path: Path) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(CSV_HEADER)
        for index in range(reference.frame_count):
            writer.writerow(
                [index, _float_text(reference.time[index])]
                + [_float_text(value) for value in reference.q_ref[index]]
                + [_float_text(value) for value in reference.dq_ref[index]]
                + [_float_text(value) for value in reference.quat_ref_wxyz[index]]
            )


def load_reference_csv(path: Path, *, source_sha256: str = "") -> ReferenceData:
    path = Path(path).expanduser().resolve()
    if not path.is_file():
        raise ContractError(f"reference CSV not found: {path}")
    try:
        with path.open("r", encoding="utf-8", newline="") as stream:
            reader = csv.reader(stream)
            header = tuple(next(reader))
            if header != CSV_HEADER:
                raise ContractError("reference CSV header does not match the Flip contract")
            rows = list(reader)
    except (OSError, StopIteration, csv.Error) as exc:
        raise ContractError(f"failed to read reference CSV {path}: {exc}") from exc
    if not rows:
        raise ContractError("reference CSV must contain at least one data row")
    frame_count = len(rows)
    values = np.empty((frame_count, len(CSV_HEADER)), dtype=np.float32)
    for row_index, row in enumerate(rows):
        if len(row) != len(CSV_HEADER):
            raise ContractError(f"CSV row {row_index} has {len(row)} columns, expected {len(CSV_HEADER)}")
        try:
            values[row_index] = np.asarray([float(value) for value in row], dtype=np.float32)
        except ValueError as exc:
            raise ContractError(f"CSV row {row_index} contains a non-numeric value") from exc
    if not np.array_equal(values[:, 0], np.arange(frame_count, dtype=np.float32)):
        raise ContractError(f"reference CSV frame column must contain 0..{frame_count - 1}")
    return _validate_reference_arrays(
        values[:, 2:14],
        values[:, 14:26],
        values[:, 26:30],
        values[:, 1],
        source_sha256=source_sha256 or sha256_file(path),
    )


def tensor_contract(onnx_module: Any, value_info: Any, role: str) -> TensorContract:
    if not value_info.type.HasField("tensor_type"):
        raise ContractError(f"ONNX {role} {value_info.name!r} is not a tensor")
    tensor_type = value_info.type.tensor_type
    if tensor_type.elem_type == onnx_module.TensorProto.FLOAT:
        dtype = "float32"
    else:
        dtype = onnx_module.TensorProto.DataType.Name(tensor_type.elem_type).lower()
    shape = []
    for dimension in tensor_type.shape.dim:
        if not dimension.HasField("dim_value"):
            raise ContractError(f"ONNX {role} {value_info.name!r} must have static dimensions")
        shape.append(int(dimension.dim_value))
    return TensorContract(value_info.name, dtype, tuple(shape))


def load_onnx_module() -> Any:
    try:
        import onnx  # type: ignore
    except ImportError as exc:
        raise ContractError("ONNX inspection requires the 'onnx' Python package") from exc
    return onnx


def validate_source_onnx(path: Path, *, run_checker: bool = True) -> Mapping[str, Any]:
    onnx = load_onnx_module()
    path = Path(path).expanduser().resolve()
    if not path.is_file():
        raise ContractError(f"source ONNX not found: {path}")
    try:
        model = onnx.load(str(path))
        if run_checker:
            onnx.checker.check_model(model)
    except Exception as exc:
        raise ContractError(f"failed to parse/check ONNX {path}: {exc}") from exc
    inputs = {item.name: tensor_contract(onnx, item, "input") for item in model.graph.input}
    if set(inputs) != {OBS_INPUT_NAME, TIME_STEP_INPUT_NAME}:
        raise ContractError(f"source ONNX inputs must be {OBS_INPUT_NAME!r} and {TIME_STEP_INPUT_NAME!r}, got {sorted(inputs)}")
    if inputs[OBS_INPUT_NAME] != TensorContract(OBS_INPUT_NAME, "float32", OBS_SHAPE):
        raise ContractError(f"source ONNX obs contract is {inputs[OBS_INPUT_NAME]}, expected float32 {OBS_SHAPE}")
    if inputs[TIME_STEP_INPUT_NAME] != TensorContract(TIME_STEP_INPUT_NAME, "float32", TIME_STEP_SHAPE):
        raise ContractError(f"source ONNX time_step contract is {inputs[TIME_STEP_INPUT_NAME]}, expected float32 {TIME_STEP_SHAPE}")
    outputs = {item.name: tensor_contract(onnx, item, "output") for item in model.graph.output}
    expected_actions = TensorContract(ACTION_OUTPUT_NAME, "float32", ACTION_SHAPE)
    if outputs.get(ACTION_OUTPUT_NAME) != expected_actions:
        raise ContractError(f"source ONNX actions contract is {outputs.get(ACTION_OUTPUT_NAME)}, expected {expected_actions}")
    for name, shape in EXPECTED_REFERENCE_OUTPUTS.items():
        expected = TensorContract(name, "float32", shape)
        if outputs.get(name) != expected:
            raise ContractError(f"source ONNX reference output {name!r} is missing or has the wrong contract")
    return {
        "model": model,
        "inputs": inputs,
        "outputs": outputs,
        "ir_version": int(model.ir_version),
        "opsets": {item.domain or "ai.onnx": int(item.version) for item in model.opset_import},
    }


def _producer_map(model: Any) -> Dict[str, Any]:
    result: Dict[str, Any] = {}
    for node in model.graph.node:
        for output in node.output:
            if output:
                result[output] = node
    return result


def graph_input_dependencies(model: Any, output_names: Iterable[str]) -> Tuple[str, ...]:
    graph_inputs = {item.name for item in model.graph.input}
    initializers = {item.name for item in model.graph.initializer}
    producers = _producer_map(model)
    visited = set()
    dependencies = set()

    def visit(value_name: str) -> None:
        if not value_name or value_name in visited or value_name in initializers:
            return
        visited.add(value_name)
        if value_name in graph_inputs:
            dependencies.add(value_name)
            return
        node = producers.get(value_name)
        if node is None:
            return
        for input_name in node.input:
            visit(input_name)

    for output_name in output_names:
        visit(output_name)
    return tuple(sorted(dependencies))


def validate_action_only_onnx(path: Path, *, run_checker: bool = True) -> Mapping[str, Any]:
    onnx = load_onnx_module()
    path = Path(path).expanduser().resolve()
    try:
        model = onnx.load(str(path))
        if run_checker:
            onnx.checker.check_model(model)
    except Exception as exc:
        raise ContractError(f"failed to parse/check action-only ONNX {path}: {exc}") from exc
    inputs = {item.name: tensor_contract(onnx, item, "input") for item in model.graph.input}
    outputs = {item.name: tensor_contract(onnx, item, "output") for item in model.graph.output}
    expected_input = TensorContract(OBS_INPUT_NAME, "float32", OBS_SHAPE)
    expected_output = TensorContract(ACTION_OUTPUT_NAME, "float32", ACTION_SHAPE)
    if inputs != {OBS_INPUT_NAME: expected_input}:
        raise ContractError(f"action-only ONNX input contract is {inputs}, expected {expected_input}")
    if outputs != {ACTION_OUTPUT_NAME: expected_output}:
        raise ContractError(f"action-only ONNX output contract is {outputs}, expected {expected_output}")
    dependencies = graph_input_dependencies(model, [ACTION_OUTPUT_NAME])
    if dependencies != (OBS_INPUT_NAME,):
        raise ContractError(f"action-only actions must depend only on obs, got {dependencies}")
    return {"model": model, "inputs": inputs, "outputs": outputs, "dependencies": dependencies}


def extract_action_only_onnx(source_path: Path, output_path: Path) -> Mapping[str, Any]:
    """Extract ``obs -> actions`` while preserving the original actor graph."""

    onnx = load_onnx_module()
    source_path = Path(source_path).expanduser().resolve()
    output_path = Path(output_path).expanduser().resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)
    try:
        onnx.utils.extract_model(
            str(source_path),
            str(output_path),
            input_names=[OBS_INPUT_NAME],
            output_names=[ACTION_OUTPUT_NAME],
        )
    except Exception as exc:
        raise ContractError(f"failed to extract action-only ONNX: {exc}") from exc
    return validate_action_only_onnx(output_path)


def deterministic_observations() -> Tuple[np.ndarray, ...]:
    rng = np.random.default_rng(4438)
    return (
        np.zeros(OBS_SHAPE, dtype=np.float32),
        np.full(OBS_SHAPE, 0.1, dtype=np.float32),
        rng.normal(0.0, 0.5, OBS_SHAPE).astype(np.float32),
        np.linspace(-1.0, 1.0, OBS_SHAPE[1], dtype=np.float32).reshape(OBS_SHAPE),
    )


def run_onnx_actions(model_path: Path, observations: Sequence[np.ndarray]) -> Tuple[np.ndarray, ...]:
    try:
        import onnxruntime as ort  # type: ignore
    except ImportError as exc:
        raise ContractError("ONNX parity requires the 'onnxruntime' Python package") from exc
    try:
        session = ort.InferenceSession(str(model_path), providers=["CPUExecutionProvider"])
        input_names = {item.name for item in session.get_inputs()}
        results = []
        for observation in observations:
            inputs: Dict[str, np.ndarray] = {OBS_INPUT_NAME: np.asarray(observation, dtype=np.float32)}
            if TIME_STEP_INPUT_NAME in input_names:
                inputs[TIME_STEP_INPUT_NAME] = np.asarray([[0.0]], dtype=np.float32)
            outputs = session.run([ACTION_OUTPUT_NAME], inputs)
            if len(outputs) != 1:
                raise ContractError("ONNX action inference did not return one output")
            result = np.asarray(outputs[0], dtype=np.float32)
            if result.shape != ACTION_SHAPE or not np.isfinite(result).all():
                raise ContractError(f"ONNX actions output is invalid: shape={result.shape}")
            results.append(result)
        return tuple(results)
    except ContractError:
        raise
    except Exception as exc:
        raise ContractError(f"ONNX Runtime action inference failed: {exc}") from exc


def compare_action_outputs(reference: Sequence[np.ndarray], candidate: Sequence[np.ndarray]) -> Dict[str, float]:
    if len(reference) != len(candidate) or not reference:
        raise ContractError("cannot compare empty or differently sized output sets")
    values = [np.abs(np.asarray(left) - np.asarray(right)) for left, right in zip(reference, candidate)]
    flattened = np.concatenate([item.reshape(-1) for item in values])
    return {"max_abs_error": float(np.max(flattened)), "mean_abs_error": float(np.mean(flattened))}


def yaml_compatible_write(path: Path, value: Mapping[str, Any]) -> None:
    """Write metadata without making PyYAML a hard runtime dependency."""

    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    try:
        import yaml  # type: ignore

        text = yaml.safe_dump(dict(value), sort_keys=False, allow_unicode=True)
    except ImportError:
        text = json.dumps(value, indent=2, ensure_ascii=False) + "\n"
    path.write_text(text, encoding="utf-8")

