#!/usr/bin/env python3
"""Strict model contract and reproducibility helpers for the HIM policy.

The training observation manager stores frames oldest first. The trained
``HIMActorModel`` reverses that axis before inference, and its ONNX wrapper
therefore consumes complete 47-value frames current first. This export
boundary is part of the model ABI.
"""

from __future__ import annotations

import hashlib
import json
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple


EXPECTED_INPUT_NAME = "obs_history"
EXPECTED_OUTPUT_NAME = "actions"
EXPECTED_INPUT_DTYPE = "float32"
EXPECTED_OUTPUT_DTYPE = "float32"
EXPECTED_RKNN_INPUT_DTYPE = "float16"
EXPECTED_RKNN_OUTPUT_DTYPE = "float16"
EXPECTED_SINGLE_OBSERVATION_SIZE = 47
EXPECTED_HISTORY_LENGTH = 6
EXPECTED_INPUT_SHAPE = (1, 282)
EXPECTED_OUTPUT_SHAPE = (1, 12)
EXPECTED_ACTION_SIZE = 12
EXPECTED_ONNX_SHA256 = "c23e3b8d0dccd68828ac07d6cf6754ee68312bfa5159b86cf68cebab7d94aca2"
CONTRACT_VERSION = 1
SCHEMA_VERSION = 1

HISTORY_ORDER = "frame_major_current_first"
TRAINING_HISTORY_ORDER = "frame_major_oldest_first"
HISTORY_TRANSFORM = "reverse_training_time_axis_at_export_boundary"

OBSERVATION_TERMS = (
    "base_ang_vel",
    "projected_gravity",
    "command",
    "phase",
    "joint_pos_rel",
    "joint_vel",
    "last_action",
)
EMBEDDED_OBSERVATION_TERMS = (
    "base_ang_vel",
    "projected_gravity",
    "command",
    "phase",
    "joint_pos",
    "joint_vel",
    "actions",
)
OBSERVATION_LAYOUT = (
    "base_ang_vel[3]",
    "projected_gravity[3]",
    "command[3]",
    "phase[2]",
    "joint_pos_rel[12]",
    "joint_vel[12]",
    "last_action[12]",
)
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
ACTION_SCALE = (0.125, 0.5, 0.5) * 4


class ContractError(RuntimeError):
    """Raised when an artifact cannot satisfy the deployment contract."""


@dataclass(frozen=True)
class TensorContract:
    name: str
    dtype: str
    shape: Tuple[int, ...]


@dataclass(frozen=True)
class ModelContract:
    input: TensorContract
    output: TensorContract
    ir_version: Optional[int]
    opsets: Tuple[Tuple[str, int], ...]
    input_batch_symbol: Optional[str]
    output_batch_symbol: Optional[str]


def _load_onnx_module() -> Any:
    try:
        import onnx  # type: ignore
    except ImportError as exc:
        raise ContractError(
            "ONNX inspection requires the Python 'onnx' package. Install the "
            "conversion requirements and retry."
        ) from exc
    return onnx


def _load_yaml(path: Path) -> Mapping[str, Any]:
    try:
        import yaml  # type: ignore

        value = yaml.safe_load(path.read_text(encoding="utf-8"))
    except ImportError:
        try:
            from ruamel.yaml import YAML  # type: ignore

            value = YAML(typ="safe").load(path.read_text(encoding="utf-8"))
        except ImportError as exc:
            raise ContractError(
                "YAML validation requires PyYAML or ruamel.yaml"
            ) from exc
    except OSError as exc:
        raise ContractError(f"failed to read YAML {path}: {exc}") from exc
    if not isinstance(value, Mapping):
        raise ContractError(f"expected a YAML mapping in {path}")
    return value


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _tensor_contract(
    onnx: Any,
    value_info: Any,
    expected_shape: Sequence[int],
    role: str,
    allow_dynamic_batch: bool,
) -> Tuple[TensorContract, Optional[str]]:
    if not value_info.type.HasField("tensor_type"):
        raise ContractError(f"graph {role} {value_info.name!r} is not a tensor")
    tensor_type = value_info.type.tensor_type
    if tensor_type.elem_type == onnx.TensorProto.FLOAT:
        dtype = "float32"
    else:
        dtype = onnx.TensorProto.DataType.Name(tensor_type.elem_type).lower()

    dimensions = list(tensor_type.shape.dim)
    if len(dimensions) != len(expected_shape):
        raise ContractError(
            f"invalid {role} rank {len(dimensions)}, expected {len(expected_shape)}"
        )

    resolved: List[int] = []
    batch_symbol: Optional[str] = None
    for axis, (dimension, expected) in enumerate(zip(dimensions, expected_shape)):
        if dimension.HasField("dim_value"):
            actual = int(dimension.dim_value)
            if actual != expected:
                raise ContractError(
                    f"invalid {role} shape at axis {axis}: {actual}, expected {expected}"
                )
            resolved.append(actual)
        elif dimension.HasField("dim_param"):
            symbol = str(dimension.dim_param)
            if not allow_dynamic_batch or axis != 0 or not symbol:
                raise ContractError(
                    f"dynamic {role} dimension at axis {axis} is not allowed"
                )
            batch_symbol = symbol
            resolved.append(int(expected))
        else:
            raise ContractError(
                f"{role} dimension at axis {axis} has no value or symbol"
            )
    return TensorContract(value_info.name, dtype, tuple(resolved)), batch_symbol


def validate_onnx(
    model_path: Path,
    *,
    run_checker: bool = True,
    allow_dynamic_batch: bool = True,
) -> ModelContract:
    """Validate names, dtypes, and specialized deployment shapes."""

    model_path = Path(model_path).expanduser().resolve()
    if not model_path.is_file():
        raise ContractError(f"ONNX model not found: {model_path}")
    onnx = _load_onnx_module()
    try:
        model = onnx.load(str(model_path))
    except Exception as exc:
        raise ContractError(f"failed to parse ONNX {model_path}: {exc}") from exc
    if run_checker:
        try:
            onnx.checker.check_model(model)
        except Exception as exc:
            raise ContractError(f"ONNX checker rejected {model_path}: {exc}") from exc

    if len(model.graph.input) != 1 or len(model.graph.output) != 1:
        raise ContractError(
            "HIM ONNX must contain exactly one graph input and one graph output"
        )
    input_contract, input_symbol = _tensor_contract(
        onnx,
        model.graph.input[0],
        EXPECTED_INPUT_SHAPE,
        "input",
        allow_dynamic_batch,
    )
    output_contract, output_symbol = _tensor_contract(
        onnx,
        model.graph.output[0],
        EXPECTED_OUTPUT_SHAPE,
        "output",
        allow_dynamic_batch,
    )
    expected_input = TensorContract(
        EXPECTED_INPUT_NAME, EXPECTED_INPUT_DTYPE, EXPECTED_INPUT_SHAPE
    )
    expected_output = TensorContract(
        EXPECTED_OUTPUT_NAME, EXPECTED_OUTPUT_DTYPE, EXPECTED_OUTPUT_SHAPE
    )
    if input_contract != expected_input:
        raise ContractError(
            f"invalid input contract {input_contract}, expected {expected_input}"
        )
    if output_contract != expected_output:
        raise ContractError(
            f"invalid output contract {output_contract}, expected {expected_output}"
        )
    if (input_symbol is None) != (output_symbol is None):
        raise ContractError("input and output batch dimensions use different forms")
    if input_symbol is not None and input_symbol != output_symbol:
        raise ContractError(
            f"input/output batch symbols differ: {input_symbol!r} != {output_symbol!r}"
        )
    return ModelContract(
        input=input_contract,
        output=output_contract,
        ir_version=int(model.ir_version) if model.ir_version else None,
        opsets=tuple(
            (str(opset.domain), int(opset.version))
            for opset in model.opset_import
        ),
        input_batch_symbol=input_symbol,
        output_batch_symbol=output_symbol,
    )


def _csv_values(value: str) -> Tuple[str, ...]:
    return tuple(item.strip() for item in value.split(",") if item.strip())


def _csv_floats(value: str) -> Tuple[float, ...]:
    try:
        return tuple(float(item) for item in _csv_values(value))
    except ValueError as exc:
        raise ContractError(f"invalid numeric ONNX metadata value {value!r}") from exc


def read_embedded_onnx_metadata(model_path: Path) -> Dict[str, str]:
    onnx = _load_onnx_module()
    model = onnx.load(str(Path(model_path).expanduser().resolve()))
    result: Dict[str, str] = {}
    for item in model.metadata_props:
        if item.key in result:
            raise ContractError(f"duplicate ONNX metadata key {item.key!r}")
        result[str(item.key)] = str(item.value)
    return result


def validate_embedded_onnx_metadata(model_path: Path) -> Dict[str, str]:
    """Validate semantics exported by the training environment itself."""

    values = read_embedded_onnx_metadata(model_path)
    required = {
        "joint_names",
        "default_joint_pos",
        "action_scale",
        "observation_names",
        "observation_terms_flatten_history_dim",
        "observation_terms_history_length",
    }
    missing = sorted(required.difference(values))
    if missing:
        raise ContractError(f"ONNX metadata is missing: {', '.join(missing)}")
    if _csv_values(values["joint_names"]) != JOINT_ORDER:
        raise ContractError("ONNX metadata joint_names does not match the deployment order")
    if _csv_values(values["observation_names"]) != EMBEDDED_OBSERVATION_TERMS:
        raise ContractError("ONNX metadata observation_names does not match HIM training")
    if _csv_floats(values["default_joint_pos"]) != DEFAULT_JOINT_POSITION:
        raise ContractError("ONNX metadata default_joint_pos does not match deployment")
    if _csv_floats(values["action_scale"]) != ACTION_SCALE:
        raise ContractError("ONNX metadata action_scale does not match deployment")
    if _csv_floats(values["observation_terms_history_length"]) != (6.0,) * 7:
        raise ContractError("ONNX observation history lengths are not all six")
    if _csv_floats(values["observation_terms_flatten_history_dim"]) != (0.0,) * 7:
        raise ContractError("ONNX history terms are not exported with a temporal axis")
    return values


def validate_policy_config(config_path: Path) -> Mapping[str, Any]:
    """Keep the human-reviewed policy profile and generated metadata aligned."""

    config_path = Path(config_path).expanduser().resolve()
    if not config_path.is_file():
        raise ContractError(f"policy config not found: {config_path}")
    values = _load_yaml(config_path)
    expected = {
        "policy_name": "himloco",
        "contract_version": CONTRACT_VERSION,
        "input_name": EXPECTED_INPUT_NAME,
        "output_name": EXPECTED_OUTPUT_NAME,
        "input_shape": list(EXPECTED_INPUT_SHAPE),
        "output_shape": list(EXPECTED_OUTPUT_SHAPE),
        "single_observation_size": EXPECTED_SINGLE_OBSERVATION_SIZE,
        "history_length": EXPECTED_HISTORY_LENGTH,
        "history_order": HISTORY_ORDER,
        "observation_terms": list(OBSERVATION_TERMS),
        "joint_order": list(JOINT_ORDER),
        "default_joint_position": list(DEFAULT_JOINT_POSITION),
        "action_scale": list(ACTION_SCALE),
    }
    errors = []
    for key, expected_value in expected.items():
        actual = values.get(key)
        if isinstance(expected_value, list) and actual is not None:
            actual = list(actual)
        if actual != expected_value:
            errors.append(f"{key}={actual!r}, expected {expected_value!r}")
    if errors:
        raise ContractError(
            f"policy config mismatch in {config_path}: " + "; ".join(errors)
        )
    return values


def _constant_tensor(model: Any, name: str) -> Optional[Any]:
    """Return the TensorProto behind a constant tensor name, if it is one."""

    for initializer in model.graph.initializer:
        if initializer.name == name:
            return initializer
    for node in model.graph.node:
        if node.op_type == "Constant" and name in node.output:
            for attribute in node.attribute:
                if attribute.name == "value":
                    return attribute.t
    return None


def prepare_rknn_compatible_onnx(source_path: Path, output_path: Path) -> Dict[str, Any]:
    """Create the reviewed compatibility graph for the Toolkit2 1.6.0 baseline.

    The source export contains an opset-18 ``ReduceL2`` whose axes are a
    second graph input. The compatibility graph replaces that one operator
    with ``Mul(x, x) -> ReduceSum(axis=-1) -> Sqrt`` while preserving the
    original opset, output tensor name, and all downstream nodes.

    The export also clamps the raw observation with ``Max(x, lower)`` followed
    by ``Min(clamped, upper)``, where the bounds are per-observation-term
    constants (``+/-10`` for the previous-action block, ``+/-100`` elsewhere).
    The bundled RK3588 runtime (librknnrt 1.6.0) has no CPU lowering for ``Min``
    and refuses to load such a model, so each ``Min(y, hi)`` becomes the
    equivalent ``y - Max(y - hi, 0)``. That keeps the graph on operators the
    1.6.0 runtime already lowers and avoids a runtime upgrade on the robot. The
    rewrite is bit-exact while the clamp is inactive, because ``y <= hi`` makes
    the inner ``Max`` exactly zero and ``y - 0`` is exact; it only rounds inside
    the saturated region, whose value the clamp discards anyway. The zero
    operand of that ``Max`` is emitted at activation rank (``[1, N]``) because
    the 1.6.0 runtime mis-executes a rank-0 constant and saturates the output.
    """

    source_path = Path(source_path).expanduser().resolve()
    output_path = Path(output_path).expanduser().resolve()
    validate_onnx(source_path)
    onnx = _load_onnx_module()
    model = onnx.load(str(source_path))
    default_opsets = [item for item in model.opset_import if item.domain == ""]
    if len(default_opsets) != 1:
        raise ContractError("expected exactly one default ONNX opset declaration")
    source_opset = int(default_opsets[0].version)
    transforms: List[str] = []
    if source_opset > 12:
        if source_opset != 18:
            raise ContractError(
                f"unsupported source opset {source_opset}; reviewed transform expects 18"
            )
        reduce_nodes = [node for node in model.graph.node if node.op_type == "ReduceL2"]
        if len(reduce_nodes) != 1 or len(reduce_nodes[0].input) != 2:
            raise ContractError("unexpected ReduceL2 pattern in opset-18 HIM export")
        reduce_node = reduce_nodes[0]
        keepdims = next(
            (
                int(attribute.i)
                for attribute in reduce_node.attribute
                if attribute.name == "keepdims"
            ),
            1,
        )
        if keepdims != 1:
            raise ContractError(
                f"ReduceL2 keepdims must be 1 for the reviewed rewrite, got {keepdims}"
            )
        axes_name = reduce_node.input[1]
        constant_nodes = {
            node.output[0]: node
            for node in model.graph.node
            if node.op_type == "Constant" and len(node.output) == 1
        }
        axes_node = constant_nodes.get(axes_name)
        if axes_node is None or len(axes_node.attribute) != 1:
            raise ContractError("ReduceL2 axes is not the expected constant")
        axes_value = onnx.numpy_helper.to_array(axes_node.attribute[0].t).tolist()
        if axes_value != [-1]:
            raise ContractError(f"unexpected ReduceL2 axes {axes_value!r}")
        other_consumers = [
            node
            for node in model.graph.node
            if node is not reduce_node and axes_name in node.input
        ]
        if other_consumers:
            raise ContractError("ReduceL2 axes constant has unexpected consumers")

        source_tensor = reduce_node.input[0]
        reduced_tensor = reduce_node.output[0]
        node_prefix = reduce_node.name or reduced_tensor
        square_tensor = f"{node_prefix}/Mul_output_0"
        sum_tensor = f"{node_prefix}/ReduceSum_output_0"
        mul_node = onnx.helper.make_node(
            "Mul",
            [source_tensor, source_tensor],
            [square_tensor],
            name=f"{node_prefix}/Mul",
        )
        reduce_sum_node = onnx.helper.make_node(
            "ReduceSum",
            [square_tensor, axes_name],
            [sum_tensor],
            keepdims=1,
            name=f"{node_prefix}/ReduceSum",
        )
        sqrt_node = onnx.helper.make_node(
            "Sqrt",
            [sum_tensor],
            [reduced_tensor],
            name=f"{node_prefix}/Sqrt",
        )

        nodes = list(model.graph.node)
        reduce_index = nodes.index(reduce_node)
        nodes[reduce_index : reduce_index + 1] = [
            mul_node,
            reduce_sum_node,
            sqrt_node,
        ]
        model.graph.ClearField("node")
        model.graph.node.extend(nodes)
        transforms.append("reduce_l2_to_mul_reduce_sum_sqrt")

    min_nodes = [node for node in model.graph.node if node.op_type == "Min"]
    if min_nodes:
        producers = {
            output: node for node in model.graph.node for output in node.output
        }
        consumers: Dict[str, List[Any]] = {}
        for node in model.graph.node:
            for name in node.input:
                consumers.setdefault(name, []).append(node)
        existing_tensors = {tensor.name for tensor in model.graph.initializer}
        existing_tensors.update(node.output[0] for node in model.graph.node)

        nodes = list(model.graph.node)
        zero_bounds: List[Any] = []
        for min_node in min_nodes:
            if len(min_node.input) != 2 or len(min_node.output) != 1:
                raise ContractError("unexpected Min pattern in HIM export")
            clamped_tensor, upper_tensor = min_node.input
            upper_constant = _constant_tensor(model, upper_tensor)
            if upper_constant is None:
                raise ContractError(
                    "Min upper bound is not a constant; the reviewed rewrite "
                    "expects a constant clamp"
                )
            max_node = producers.get(clamped_tensor)
            if (
                max_node is None
                or max_node.op_type != "Max"
                or len(max_node.input) != 2
                or len(max_node.output) != 1
            ):
                raise ContractError("Min input is not the expected clamp pattern")
            lower_tensor = max_node.input[1]
            if _constant_tensor(model, lower_tensor) is None:
                raise ContractError(
                    "Max lower bound is not a constant; the reviewed rewrite "
                    "expects a constant clamp"
                )
            if len(consumers.get(clamped_tensor, [])) != 1:
                raise ContractError(
                    "clamped tensor has unexpected consumers beyond the Min node"
                )
            clamp_tensor = min_node.output[0]
            prefix = min_node.name or clamp_tensor
            zero_name = f"{prefix}/zero"
            if zero_name in existing_tensors:
                raise ContractError(f"clamp helper name {zero_name!r} already exists")
            existing_tensors.add(zero_name)
            # The zero must carry the activation rank: the bundled 1.6.0
            # runtime mis-executes a rank-0 constant and saturates the policy
            # output, while a rank-2 zero broadcasts exactly as intended.
            bound_elements = 1
            for dimension in upper_constant.dims:
                bound_elements *= int(dimension)
            zero_bounds.append(
                onnx.helper.make_tensor(
                    zero_name,
                    upper_constant.data_type,
                    [1, bound_elements],
                    [0.0] * bound_elements,
                )
            )
            offset_tensor = f"{prefix}/Sub_offset_output_0"
            excess_tensor = f"{prefix}/Max_excess_output_0"
            offset_node = onnx.helper.make_node(
                "Sub",
                [clamped_tensor, upper_tensor],
                [offset_tensor],
                name=f"{prefix}/Sub_offset",
            )
            excess_node = onnx.helper.make_node(
                "Max",
                [offset_tensor, zero_name],
                [excess_tensor],
                name=f"{prefix}/Max_excess",
            )
            clamp_node = onnx.helper.make_node(
                "Sub",
                [clamped_tensor, excess_tensor],
                [clamp_tensor],
                name=f"{prefix}/Sub_clamp",
            )
            min_index = next(
                position
                for position, node in enumerate(nodes)
                if node is min_node
            )
            nodes[min_index] = clamp_node
            nodes.insert(min_index, offset_node)
            nodes.insert(min_index + 1, excess_node)
        model.graph.ClearField("node")
        model.graph.node.extend(nodes)
        if zero_bounds:
            model.graph.initializer.extend(zero_bounds)
        transforms.append("min_to_sub_max_clamp")

    transform = "+".join(transforms) if transforms else "none"
    onnx.checker.check_model(model)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    onnx.save(model, str(output_path))
    validate_onnx(output_path)
    return {
        "source_opset": source_opset,
        "compatibility_opset": int(default_opsets[0].version),
        "compatibility_transform": transform,
        "compatibility_onnx_sha256": sha256_file(output_path),
    }


def golden_inputs() -> Dict[str, Any]:
    """Return deterministic vectors shared by ONNX and RKNN parity checks."""

    try:
        import numpy as np  # type: ignore
    except ImportError as exc:
        raise ContractError("golden inference requires NumPy") from exc
    indices = np.arange(EXPECTED_INPUT_SHAPE[1], dtype=np.float32)
    # Small, distinct frame sentinels keep the vector inside a realistic policy
    # range while making the current->oldest order unambiguous.
    chronological = [
        np.full(47, value * 0.02, dtype=np.float32) for value in range(6)
    ]
    return {
        "zeros": np.zeros(EXPECTED_INPUT_SHAPE, dtype=np.float32),
        "ramp": np.linspace(-1.0, 1.0, 282, dtype=np.float32).reshape(1, -1),
        "modular": (((indices * 37.0) % 101.0) - 50.0).reshape(1, -1) / 100.0,
        # Frames 0..5 represent oldest..current. The exported ABI is current first.
        "history_sentinel": np.concatenate(tuple(reversed(chronological))).reshape(1, -1),
    }


def run_onnx_inference(model_path: Path, inputs: Mapping[str, Any]) -> Dict[str, Any]:
    try:
        import onnxruntime as ort  # type: ignore
    except ImportError as exc:
        raise ContractError("CPU smoke/parity requires the 'onnxruntime' package") from exc
    try:
        session = ort.InferenceSession(
            str(Path(model_path).expanduser().resolve()),
            providers=["CPUExecutionProvider"],
        )
        return {
            name: session.run([EXPECTED_OUTPUT_NAME], {EXPECTED_INPUT_NAME: value})[0]
            for name, value in inputs.items()
        }
    except Exception as exc:
        raise ContractError(f"ONNX Runtime inference failed: {exc}") from exc


def validate_golden_outputs(
    golden_path: Path,
    model_path: Path,
    inputs: Mapping[str, Any],
    outputs: Mapping[str, Any],
) -> Mapping[str, Any]:
    """Verify deterministic inputs and CPU outputs against the pinned fixture."""

    import numpy as np  # type: ignore

    golden_path = Path(golden_path).expanduser().resolve()
    try:
        fixture = json.loads(golden_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ContractError(f"failed to read golden fixture {golden_path}: {exc}") from exc
    if fixture.get("source_onnx_sha256") != sha256_file(model_path):
        raise ContractError("golden fixture is bound to a different ONNX model")
    if fixture.get("training_history_order") != TRAINING_HISTORY_ORDER:
        raise ContractError("golden fixture training history order is invalid")
    if fixture.get("onnx_input_history_order") != HISTORY_ORDER:
        raise ContractError("golden fixture ONNX history order is invalid")
    cases = fixture.get("cases")
    if not isinstance(cases, Mapping) or cases.keys() != inputs.keys():
        raise ContractError("golden fixture case names differ from generated inputs")
    for name, input_value in inputs.items():
        case = cases[name]
        if not isinstance(case, Mapping):
            raise ContractError(f"golden case {name!r} is not a mapping")
        input_sha = hashlib.sha256(
            np.asarray(input_value, dtype=np.float32).tobytes()
        ).hexdigest()
        if case.get("input_sha256") != input_sha:
            raise ContractError(f"golden case {name!r} input hash changed")
        expected = np.asarray(case.get("actions"), dtype=np.float32).reshape(1, 12)
        actual = np.asarray(outputs[name], dtype=np.float32)
        if not np.allclose(actual, expected, rtol=1.0e-6, atol=1.0e-6):
            maximum = float(np.max(np.abs(actual - expected)))
            raise ContractError(
                f"golden case {name!r} output changed (max_abs_error={maximum:.8g})"
            )
    return fixture


def compare_outputs(
    reference: Mapping[str, Any],
    candidate: Mapping[str, Any],
    *,
    max_abs_tolerance: float,
    mean_abs_tolerance: float,
) -> Dict[str, Any]:
    import numpy as np  # type: ignore

    if reference.keys() != candidate.keys():
        raise ContractError("parity result case names differ")
    case_stats: Dict[str, Dict[str, float]] = {}
    all_errors = []
    for name in reference:
        expected = np.asarray(reference[name], dtype=np.float32)
        actual = np.asarray(candidate[name], dtype=np.float32)
        if expected.shape != EXPECTED_OUTPUT_SHAPE or actual.shape != EXPECTED_OUTPUT_SHAPE:
            raise ContractError(f"parity case {name!r} has an invalid output shape")
        if not np.isfinite(expected).all() or not np.isfinite(actual).all():
            raise ContractError(f"parity case {name!r} contains non-finite values")
        error = np.abs(expected - actual)
        all_errors.append(error.reshape(-1))
        case_stats[name] = {
            "max_abs_error": float(error.max()),
            "mean_abs_error": float(error.mean()),
        }
    merged = np.concatenate(all_errors)
    result: Dict[str, Any] = {
        "case_count": len(case_stats),
        "max_abs_error": float(merged.max()),
        "mean_abs_error": float(merged.mean()),
        "cases": case_stats,
    }
    if result["max_abs_error"] > max_abs_tolerance:
        raise ContractError(
            f"parity max abs error {result['max_abs_error']:.8g} exceeds "
            f"{max_abs_tolerance:.8g}"
        )
    if result["mean_abs_error"] > mean_abs_tolerance:
        raise ContractError(
            f"parity mean abs error {result['mean_abs_error']:.8g} exceeds "
            f"{mean_abs_tolerance:.8g}"
        )
    return result


def build_metadata(
    onnx_path: Path,
    rknn_path: Path,
    contract: ModelContract,
    conversion: Mapping[str, Any],
    parity: Mapping[str, Any],
) -> Dict[str, Any]:
    rknn_sha = sha256_file(rknn_path)
    return {
        "schema_version": SCHEMA_VERSION,
        "contract_version": CONTRACT_VERSION,
        "policy_name": "himloco",
        "framework": "rsl_rl",
        "source_onnx": Path(onnx_path).name,
        "source_onnx_sha256": sha256_file(onnx_path),
        "rknn_model": Path(rknn_path).name,
        "rknn_sha256": rknn_sha,
        # Kept for the existing runtime hash validator.
        "model_sha256": rknn_sha,
        "input_name": contract.input.name,
        "input_dtype": contract.input.dtype,
        "source_onnx_input_dtype": contract.input.dtype,
        "rknn_input_dtype": conversion["rknn_input_dtype"],
        "host_input_dtype": "float32",
        "input_shape": list(contract.input.shape),
        "output_name": contract.output.name,
        "output_dtype": contract.output.dtype,
        "source_onnx_output_dtype": contract.output.dtype,
        "rknn_output_dtype": conversion["rknn_output_dtype"],
        "requested_output_dtype": "float32",
        "output_shape": list(contract.output.shape),
        "action_size": EXPECTED_ACTION_SIZE,
        "single_observation_size": EXPECTED_SINGLE_OBSERVATION_SIZE,
        "history_length": EXPECTED_HISTORY_LENGTH,
        "history_order": HISTORY_ORDER,
        "training_history_order": TRAINING_HISTORY_ORDER,
        "history_transform": HISTORY_TRANSFORM,
        "observation_terms": list(OBSERVATION_TERMS),
        "observation_layout": list(OBSERVATION_LAYOUT),
        "joint_order": list(JOINT_ORDER),
        "default_joint_position": list(DEFAULT_JOINT_POSITION),
        "action_scale": list(ACTION_SCALE),
        "phase_period_seconds": 0.6,
        "policy_dt_seconds": 0.02,
        "conversion_tool": "rknn-toolkit2",
        "conversion_tool_version": conversion["toolkit_version"],
        "conversion_target": conversion["target"],
        "conversion_quantized": False,
        "source_onnx_opset": conversion["source_opset"],
        "rknn_compatibility_opset": conversion["compatibility_opset"],
        "rknn_compatibility_transform": conversion["compatibility_transform"],
        "rknn_compatibility_onnx": conversion["compatibility_onnx"],
        "rknn_compatibility_onnx_sha256": conversion[
            "compatibility_onnx_sha256"
        ],
        "onnx_compatibility_max_abs_error": conversion[
            "onnx_compatibility_max_abs_error"
        ],
        "parity_backend": "rknn_toolkit2_simulator",
        "parity_case_count": parity["case_count"],
        "parity_max_abs_error": parity["max_abs_error"],
        "parity_mean_abs_error": parity["mean_abs_error"],
        "parity_max_abs_tolerance": conversion["parity_max_abs_tolerance"],
        "parity_mean_abs_tolerance": conversion["parity_mean_abs_tolerance"],
        "golden_vectors_sha256": conversion["golden_vectors_sha256"],
        "board_runtime_verified": False,
    }


def _yaml_scalar(value: Any) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    if value is None:
        return "null"
    if isinstance(value, (int, float)):
        return repr(value)
    return json.dumps(str(value), ensure_ascii=False)


def _yaml_sequence(values: Iterable[Any]) -> str:
    return "[" + ", ".join(_yaml_scalar(value) for value in values) + "]"


def render_metadata(metadata: Mapping[str, Any]) -> str:
    block_lists = {"observation_terms", "observation_layout", "joint_order"}
    lines = [
        "# Generated by tools/model_convert/onnx2rknn.py; do not edit by hand."
    ]
    for key, value in metadata.items():
        if isinstance(value, (list, tuple)):
            if key in block_lists:
                lines.append(f"{key}:")
                lines.extend(f"  - {_yaml_scalar(item)}" for item in value)
            else:
                lines.append(f"{key}: {_yaml_sequence(value)}")
        else:
            lines.append(f"{key}: {_yaml_scalar(value)}")
    return "\n".join(lines) + "\n"


def write_metadata(path: Path, metadata: Mapping[str, Any]) -> None:
    path = Path(path).expanduser().resolve()
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.tmp")
    try:
        temporary.write_text(render_metadata(metadata), encoding="utf-8")
        os.replace(temporary, path)
    finally:
        if temporary.exists():
            temporary.unlink()


def validate_metadata(
    path: Path,
    onnx_path: Path,
    rknn_path: Path,
    contract: ModelContract,
) -> Mapping[str, Any]:
    path = Path(path).expanduser().resolve()
    if not path.is_file():
        raise ContractError(f"metadata not found: {path}")
    values = _load_yaml(path)
    expected = {
        "schema_version": SCHEMA_VERSION,
        "contract_version": CONTRACT_VERSION,
        "policy_name": "himloco",
        "source_onnx_sha256": sha256_file(onnx_path),
        "rknn_sha256": sha256_file(rknn_path),
        "model_sha256": sha256_file(rknn_path),
        "input_name": contract.input.name,
        "input_dtype": contract.input.dtype,
        "source_onnx_input_dtype": contract.input.dtype,
        "rknn_input_dtype": EXPECTED_RKNN_INPUT_DTYPE,
        "host_input_dtype": "float32",
        "input_shape": list(contract.input.shape),
        "output_name": contract.output.name,
        "output_dtype": contract.output.dtype,
        "source_onnx_output_dtype": contract.output.dtype,
        "rknn_output_dtype": EXPECTED_RKNN_OUTPUT_DTYPE,
        "requested_output_dtype": "float32",
        "output_shape": list(contract.output.shape),
        "action_size": EXPECTED_ACTION_SIZE,
        "single_observation_size": EXPECTED_SINGLE_OBSERVATION_SIZE,
        "history_length": EXPECTED_HISTORY_LENGTH,
        "history_order": HISTORY_ORDER,
        "training_history_order": TRAINING_HISTORY_ORDER,
        "observation_terms": list(OBSERVATION_TERMS),
        "joint_order": list(JOINT_ORDER),
        "default_joint_position": list(DEFAULT_JOINT_POSITION),
        "action_scale": list(ACTION_SCALE),
    }
    errors = []
    for key, expected_value in expected.items():
        actual = values.get(key)
        if isinstance(expected_value, list) and actual is not None:
            actual = list(actual)
        if actual != expected_value:
            errors.append(f"{key}={actual!r}, expected {expected_value!r}")
    if errors:
        raise ContractError(f"metadata mismatch in {path}: " + "; ".join(errors))
    return values


def print_contract(contract: ModelContract) -> None:
    batch = (
        f"dynamic batch {contract.input_batch_symbol!r} specialized to 1"
        if contract.input_batch_symbol
        else "static batch 1"
    )
    print(
        "Validated ONNX contract: "
        f"{contract.input.name} {contract.input.dtype} {list(contract.input.shape)} -> "
        f"{contract.output.name} {contract.output.dtype} {list(contract.output.shape)} "
        f"({batch})"
    )
