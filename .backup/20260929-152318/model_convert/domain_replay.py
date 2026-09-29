#!/usr/bin/env python3
"""Capture a real MuJoCo deployment rollout and replay it in RKNN Toolkit2.

The two stages intentionally run in separate Python environments on this
machine: the reference deployment venv supplies MuJoCo, while the pinned
Toolkit2 wheel is installed for the system Python.  The fixture is therefore
the explicit hand-off between capture and replay.

Capture::

    /home/sunteng/projects/legged_wbc_mjlab/.venv/bin/python \
      tools/model_convert/domain_replay.py capture

Replay::

    PYTHONPATH=/tmp/sim2real_rknn_lib python3 \
      tools/model_convert/domain_replay.py replay

Verify (does not require MuJoCo or RKNN Toolkit2)::

    /home/sunteng/projects/legged_wbc_mjlab/.venv/bin/python \
      tools/model_convert/domain_replay.py verify
"""

from __future__ import annotations

import argparse
import hashlib
import importlib.metadata
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from typing import Any, Dict, Iterable, Mapping, Sequence
from unittest import mock
import zipfile


SCRIPT_DIR = Path(__file__).resolve().parent
REPOSITORY_ROOT = SCRIPT_DIR.parents[1]
POLICY_DIRECTORY = REPOSITORY_ROOT / "policy" / "himloco"
DEFAULT_ONNX = POLICY_DIRECTORY / "policy.onnx"
DEFAULT_RKNN = POLICY_DIRECTORY / "policy.rknn"
DEFAULT_REFERENCE_ROOT = Path("/home/sunteng/projects/legged_wbc_mjlab")
DEFAULT_FIXTURE = SCRIPT_DIR / "golden" / "himloco_domain_rollout.npz"
DEFAULT_REPORT = SCRIPT_DIR / "golden" / "himloco_domain_replay_report.json"

SAMPLE_COUNT = 512
OBSERVATION_SIZE = 282
ACTION_SIZE = 12
FRAME_SIZE = 47
HISTORY_SIZE = 6
NEAR_ZERO_THRESHOLD = 0.05
NEAR_ZERO_EPSILON = 1.0e-6
MAX_ABS_TOLERANCE = 0.02
MEAN_ABS_TOLERANCE = 0.01
ONNX_REPLAY_TOLERANCE = 5.0e-7
EXPECTED_ONNX_SHA256 = (
    "4ae27c6be1598e303fba0bf2bc0769874e199cf0380a38247c7782adb55ba475"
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
ACTION_SCALE = (0.125, 0.5, 0.5) * 4
# Training clips raw policy actions at +/-ACTION_CLIP (rl_cfg clip_actions and the
# ONNX ``him_action_clip`` value), so the reference deployment must clip too.
ACTION_CLIP = 10.0
DEFAULT_JOINT_POSITION = (0.0, 0.9, -1.8) * 4
COMMAND_SCHEDULE = (
    {"name": "zero", "start": 0, "end": 64, "command": (0.0, 0.0, 0.0)},
    {"name": "forward", "start": 64, "end": 192, "command": (0.30, 0.0, 0.0)},
    {"name": "lateral", "start": 192, "end": 288, "command": (0.0, 0.20, 0.0)},
    {"name": "yaw", "start": 288, "end": 384, "command": (0.0, 0.0, 0.25)},
    {
        "name": "combined",
        "start": 384,
        "end": SAMPLE_COUNT,
        "command": (0.20, -0.10, 0.15),
    },
)
REFERENCE_FILES = (
    "deploy/include/config.py",
    "deploy/include/fsm.py",
    "deploy/include/inputs.py",
    "deploy/include/math_utils.py",
    "deploy/include/mujoco_bridge.py",
    "deploy/include/policy.py",
    "deploy/include/types.py",
    "deploy/task/ri_4438_him/config/sim2sim.yaml",
    "deploy/scene/terrain/scene_ri_4438_terrain.xml",
    "deploy/scene/terrain/assets/height_field.png",
    "src/assets/robots/ri_4438/xmls/ri_4438.xml",
)


class ReplayError(RuntimeError):
    pass


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _array_sha256(value: Any) -> str:
    import numpy as np

    array = np.ascontiguousarray(value)
    digest = hashlib.sha256()
    digest.update(str(array.dtype).encode("ascii"))
    digest.update(b"\0")
    digest.update(json.dumps(list(array.shape), separators=(",", ":")).encode("ascii"))
    digest.update(b"\0")
    digest.update(array.tobytes(order="C"))
    return digest.hexdigest()


def _tree_sha256(root: Path) -> tuple[str, int]:
    digest = hashlib.sha256()
    files = sorted(path for path in root.rglob("*") if path.is_file())
    for path in files:
        relative = path.relative_to(root).as_posix().encode("utf-8")
        digest.update(len(relative).to_bytes(4, "little"))
        digest.update(relative)
        with path.open("rb") as stream:
            for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                digest.update(chunk)
    return digest.hexdigest(), len(files)


def _write_json(path: Path, value: Mapping[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.tmp")
    temporary.write_text(
        json.dumps(value, indent=2, sort_keys=True, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    os.replace(temporary, path)


def _write_deterministic_npz(path: Path, arrays: Mapping[str, Any]) -> None:
    """Write an NPZ with fixed ZIP metadata so identical arrays hash equally."""

    import numpy as np

    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.tmp")
    with zipfile.ZipFile(
        temporary, mode="w", compression=zipfile.ZIP_DEFLATED, compresslevel=9
    ) as archive:
        for name in sorted(arrays):
            buffer = io.BytesIO()
            np.lib.format.write_array(
                buffer, np.ascontiguousarray(arrays[name]), allow_pickle=False
            )
            member = zipfile.ZipInfo(f"{name}.npy", date_time=(1980, 1, 1, 0, 0, 0))
            member.compress_type = zipfile.ZIP_DEFLATED
            member.external_attr = 0o100644 << 16
            archive.writestr(member, buffer.getvalue(), compress_type=zipfile.ZIP_DEFLATED)
    os.replace(temporary, path)


def _read_fixture(path: Path) -> Dict[str, Any]:
    import numpy as np

    if not path.is_file():
        raise ReplayError(f"rollout fixture not found: {path}")
    with np.load(path, allow_pickle=False) as archive:
        return {name: archive[name].copy() for name in archive.files}


def _command_for_sample(index: int) -> tuple[float, float, float]:
    for segment in COMMAND_SCHEDULE:
        if int(segment["start"]) <= index < int(segment["end"]):
            return tuple(float(value) for value in segment["command"])
    raise ReplayError(f"no command schedule entry for sample {index}")


def _git_output(root: Path, *arguments: str) -> str:
    result = subprocess.run(
        ["git", "-C", str(root), *arguments],
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False,
    )
    return result.stdout.strip() if result.returncode == 0 else "unavailable"


def _capture(
    reference_root: Path,
    onnx_path: Path,
    fixture_path: Path,
    report_path: Path,
) -> Mapping[str, Any]:
    import numpy as np

    reference_root = reference_root.resolve()
    config_path = reference_root / "deploy/task/ri_4438_him/config/sim2sim.yaml"
    missing = [item for item in REFERENCE_FILES if not (reference_root / item).is_file()]
    if missing:
        raise ReplayError("missing reference deployment files: " + ", ".join(missing))
    if _sha256(onnx_path) != EXPECTED_ONNX_SHA256:
        raise ReplayError("capture ONNX does not match the pinned HIM policy")

    # The reference checkout is read-only input.  Prevent imports from creating
    # __pycache__ there and redirect its generated MuJoCo XML to /tmp.
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(reference_root))
    from deploy.include.config import load_config
    from deploy.include.fsm import LocomotionFSM, State
    from deploy.include.inputs import CommandBus
    import deploy.include.mujoco_bridge as bridge
    from deploy.include.policy import OnnxPolicy
    import mujoco
    import onnxruntime as ort

    cfg = load_config(config_path, "ri_4438_him", onnx_path)
    expected_contract = {
        "observation_dim": OBSERVATION_SIZE,
        "action_dim": ACTION_SIZE,
        "history_size": HISTORY_SIZE,
        "history_order": "current-first",
        "control_dt": 0.02,
        "timestep": 0.005,
        "noise": False,
    }
    for name, expected in expected_contract.items():
        if getattr(cfg, name) != expected:
            raise ReplayError(
                f"reference deployment {name}={getattr(cfg, name)!r}, expected {expected!r}"
            )
    if tuple(cfg.joint_names) != JOINT_ORDER:
        raise ReplayError("reference deployment joint order differs from policy ABI")
    if not np.array_equal(cfg.action_scale, np.asarray(ACTION_SCALE)):
        raise ReplayError("reference deployment action scale differs from policy ABI")
    if cfg.action_clip != ACTION_CLIP:
        raise ReplayError(
            f"reference deployment action clip {cfg.action_clip!r} differs from "
            f"the policy ABI value {ACTION_CLIP!r}"
        )

    base_policy = OnnxPolicy(
        onnx_path, cfg.observation_dim, cfg.action_dim, action_clip=cfg.action_clip
    )
    commands = CommandBus(cfg.command_limit, cfg.command_deadzone)

    class RecordingPolicy:
        def __init__(self) -> None:
            self.backend = None
            self.observations: list[Any] = []
            self.actions: list[Any] = []
            self.sim_times: list[float] = []
            self.base_positions: list[Any] = []
            self.base_quaternions: list[Any] = []
            self.joint_positions: list[Any] = []
            self.joint_targets: list[Any] = []
            self.requested_commands: list[Any] = []

        @property
        def available(self) -> bool:
            return True

        def __call__(self, observation: Any) -> Any:
            if self.backend is None:
                raise ReplayError("recording backend was not attached")
            action = base_policy(observation)
            self.observations.append(np.asarray(observation, dtype=np.float32).copy())
            self.actions.append(np.asarray(action, dtype=np.float32).copy())
            self.sim_times.append(float(self.backend.data.time))
            self.base_positions.append(
                np.asarray(self.backend.data.qpos[:3], dtype=np.float32).copy()
            )
            self.base_quaternions.append(
                np.asarray(self.backend.data.qpos[3:7], dtype=np.float32).copy()
            )
            self.joint_positions.append(
                np.asarray(
                    self.backend.data.qpos[self.backend.joint_qpos], dtype=np.float32
                ).copy()
            )
            self.joint_targets.append(
                np.asarray(cfg.default_joint + cfg.action_scale * action, dtype=np.float32)
            )
            self.requested_commands.append(commands.command().astype(np.float32))
            return action

    recorder = RecordingPolicy()
    original_named_temporary_file = bridge.tempfile.NamedTemporaryFile

    with tempfile.TemporaryDirectory(prefix="himloco_domain_rollout_") as temporary:
        def redirected_temporary_file(*args: Any, **kwargs: Any) -> Any:
            kwargs["dir"] = temporary
            return original_named_temporary_file(*args, **kwargs)

        with mock.patch.object(
            bridge.tempfile, "NamedTemporaryFile", redirected_temporary_file
        ):
            backend = bridge.MujocoBackend(cfg)
        recorder.backend = backend
        fsm = LocomotionFSM(cfg, backend, recorder, commands)
        physics_steps = 0
        try:
            while len(recorder.observations) < SAMPLE_COUNT:
                if physics_steps >= 12000:
                    raise ReplayError(
                        f"rollout timed out with {len(recorder.observations)} samples"
                    )
                if fsm.state is State.RL:
                    commands.set_command(*_command_for_sample(len(recorder.observations)))
                fsm.step()
                physics_steps += 1
                if fsm.state is State.FAULT:
                    raise ReplayError(
                        f"reference deployment entered FAULT: {fsm._fault_reason}"
                    )
        finally:
            backend.close()

    arrays: Dict[str, Any] = {
        "observations": np.asarray(recorder.observations, dtype=np.float32),
        "onnx_actions": np.asarray(recorder.actions, dtype=np.float32),
        "sim_times": np.asarray(recorder.sim_times, dtype=np.float64),
        "base_positions": np.asarray(recorder.base_positions, dtype=np.float32),
        "base_quaternions": np.asarray(recorder.base_quaternions, dtype=np.float32),
        "joint_positions": np.asarray(recorder.joint_positions, dtype=np.float32),
        "joint_targets": np.asarray(recorder.joint_targets, dtype=np.float32),
        "requested_commands": np.asarray(
            recorder.requested_commands, dtype=np.float32
        ),
    }
    _validate_capture_arrays(arrays)
    _write_deterministic_npz(fixture_path, arrays)

    mesh_tree = reference_root / "src/assets/robots/ri_4438/xmls/assets"
    mesh_tree_sha, mesh_count = _tree_sha256(mesh_tree)
    report: Dict[str, Any] = {
        "schema_version": 1,
        "status": "captured",
        "provenance": {
            "kind": "headless_mujoco_sim2sim_rollout",
            "synthetic": False,
            "reference_root": str(reference_root),
            "reference_git_commit": _git_output(reference_root, "rev-parse", "HEAD"),
            "reference_git_dirty": bool(
                _git_output(reference_root, "status", "--porcelain")
            ),
            "reference_file_sha256": {
                item: _sha256(reference_root / item) for item in REFERENCE_FILES
            },
            "reference_mesh_tree_sha256": mesh_tree_sha,
            "reference_mesh_file_count": mesh_count,
            "mujoco_version": str(mujoco.__version__),
            "capture_onnxruntime_version": str(ort.__version__),
            "source_onnx_sha256": _sha256(onnx_path),
        },
        "simulation": {
            "terrain": str(cfg.terrain_name),
            "timestep_seconds": float(cfg.timestep),
            "policy_dt_seconds": float(cfg.control_dt),
            "decimation": int(round(cfg.control_dt / cfg.timestep)),
            "noise": bool(cfg.noise),
            "sample_count": SAMPLE_COUNT,
            "duration_seconds": float(
                arrays["sim_times"][-1] - arrays["sim_times"][0] + cfg.control_dt
            ),
            "physics_steps_including_startup": physics_steps,
            "history_order": "frame_major_current_first",
            "command_schedule": [
                {
                    **{key: value for key, value in segment.items() if key != "command"},
                    "command": list(segment["command"]),
                }
                for segment in COMMAND_SCHEDULE
            ],
            "base_displacement_meters": float(
                np.linalg.norm(arrays["base_positions"][-1] - arrays["base_positions"][0])
            ),
        },
        "contract": {
            "input_name": "obs_history",
            "input_shape": [1, OBSERVATION_SIZE],
            "output_name": "actions",
            "output_shape": [1, ACTION_SIZE],
            "joint_order": list(JOINT_ORDER),
            "action_scale": list(ACTION_SCALE),
            "default_joint_position": list(DEFAULT_JOINT_POSITION),
        },
        "fixture": {
            "path": fixture_path.name,
            "sha256": _sha256(fixture_path),
            "array_sha256": {
                name: _array_sha256(value) for name, value in arrays.items()
            },
        },
    }
    _write_json(report_path, report)
    return report


def _validate_capture_arrays(arrays: Mapping[str, Any]) -> None:
    import numpy as np

    expected_shapes = {
        "observations": (SAMPLE_COUNT, OBSERVATION_SIZE),
        "onnx_actions": (SAMPLE_COUNT, ACTION_SIZE),
        "sim_times": (SAMPLE_COUNT,),
        "base_positions": (SAMPLE_COUNT, 3),
        "base_quaternions": (SAMPLE_COUNT, 4),
        "joint_positions": (SAMPLE_COUNT, ACTION_SIZE),
        "joint_targets": (SAMPLE_COUNT, ACTION_SIZE),
        "requested_commands": (SAMPLE_COUNT, 3),
    }
    for name, shape in expected_shapes.items():
        if name not in arrays or arrays[name].shape != shape:
            raise ReplayError(
                f"fixture array {name!r} has shape {getattr(arrays.get(name), 'shape', None)}, expected {shape}"
            )
        if not np.all(np.isfinite(arrays[name])):
            raise ReplayError(f"fixture array {name!r} contains non-finite values")
    frames = arrays["observations"].reshape(SAMPLE_COUNT, HISTORY_SIZE, FRAME_SIZE)
    history_error = float(np.max(np.abs(frames[1:, 1:] - frames[:-1, :-1])))
    if history_error != 0.0:
        raise ReplayError(
            f"rollout history is not a continuous current-first stream: {history_error}"
        )
    if not np.all(np.diff(arrays["sim_times"]) > 0.0):
        raise ReplayError("rollout simulation time is not strictly increasing")
    expected_targets = np.asarray(DEFAULT_JOINT_POSITION) + np.asarray(
        ACTION_SCALE
    ) * arrays["onnx_actions"]
    if not np.allclose(arrays["joint_targets"], expected_targets, rtol=0.0, atol=2e-7):
        raise ReplayError("captured joint target mapping differs from the policy contract")
    for segment in COMMAND_SCHEDULE:
        requested = arrays["requested_commands"][int(segment["start"]):int(segment["end"])]
        if not np.allclose(requested, segment["command"], rtol=0.0, atol=1e-7):
            raise ReplayError(f"captured command segment {segment['name']!r} differs")


def _distribution(value: Any) -> Dict[str, float]:
    import numpy as np

    flat = np.asarray(value, dtype=np.float64).reshape(-1)
    return {
        "max": float(np.max(flat)),
        "mean": float(np.mean(flat)),
        "p95": float(np.percentile(flat, 95)),
        "p99": float(np.percentile(flat, 99)),
    }


def _compute_stats(reference: Any, candidate: Any) -> Dict[str, Any]:
    import numpy as np

    reference = np.asarray(reference, dtype=np.float32)
    candidate = np.asarray(candidate, dtype=np.float32)
    if reference.shape != (SAMPLE_COUNT, ACTION_SIZE) or candidate.shape != reference.shape:
        raise ReplayError("action arrays do not satisfy the replay contract")
    error = np.abs(reference.astype(np.float64) - candidate.astype(np.float64))
    scales = np.asarray(ACTION_SCALE, dtype=np.float64)
    joint_error = error * scales
    near_zero = np.abs(reference.astype(np.float64)) <= NEAR_ZERO_THRESHOLD
    near_error = error[near_zero]
    raw_relative = near_error / np.maximum(
        np.abs(reference.astype(np.float64)[near_zero]), NEAR_ZERO_EPSILON
    )
    floored_relative = near_error / np.maximum(
        np.abs(reference.astype(np.float64)[near_zero]), NEAR_ZERO_THRESHOLD
    )
    per_joint = {}
    for index, name in enumerate(JOINT_ORDER):
        per_joint[name] = {
            "action_abs_error": _distribution(error[:, index]),
            "joint_target_abs_error_radians": _distribution(joint_error[:, index]),
        }
    return {
        "action_abs_error": _distribution(error),
        "joint_target_abs_error_radians": _distribution(joint_error),
        "per_joint": per_joint,
        "near_zero": {
            "reference_abs_threshold": NEAR_ZERO_THRESHOLD,
            "element_count": int(np.count_nonzero(near_zero)),
            "element_fraction": float(np.mean(near_zero)),
            "absolute_error": _distribution(near_error),
            "raw_relative_error": {
                "denominator_epsilon": NEAR_ZERO_EPSILON,
                **_distribution(raw_relative),
            },
            "threshold_floored_relative_error": {
                "denominator_floor": NEAR_ZERO_THRESHOLD,
                **_distribution(floored_relative),
            },
        },
    }


def _replay(
    onnx_path: Path,
    rknn_path: Path,
    fixture_path: Path,
    report_path: Path,
) -> Mapping[str, Any]:
    import numpy as np
    import onnxruntime as ort

    sys.path.insert(0, str(SCRIPT_DIR))
    from model_contract import prepare_rknn_compatible_onnx
    from onnx2rknn import _validate_compiled_io_contract
    from rknn.api import RKNN

    arrays = _read_fixture(fixture_path)
    _validate_capture_arrays(arrays)
    if _sha256(onnx_path) != EXPECTED_ONNX_SHA256:
        raise ReplayError("replay ONNX does not match the pinned HIM policy")
    if not report_path.is_file():
        raise ReplayError("capture report is missing; run capture before replay")
    report = json.loads(report_path.read_text(encoding="utf-8"))

    session = ort.InferenceSession(str(onnx_path), providers=["CPUExecutionProvider"])
    fresh_onnx = np.asarray(
        session.run(["actions"], {"obs_history": arrays["observations"]})[0],
        dtype=np.float32,
    )
    onnx_replay_error = np.abs(fresh_onnx - arrays["onnx_actions"])
    if float(onnx_replay_error.max()) > ONNX_REPLAY_TOLERANCE:
        raise ReplayError(
            "captured ONNX actions cannot be reproduced: max abs error "
            f"{float(onnx_replay_error.max())}"
        )

    # Toolkit2 1.6.0 cannot execute a model loaded with load_rknn() in its
    # simulator.  Probe that SDK capability, then use the exact hash-pinned
    # source and reviewed compatibility transform used to publish the artifact.
    direct = RKNN(verbose=False)
    direct_load_code = int(direct.load_rknn(str(rknn_path)))
    direct_init_code = int(direct.init_runtime()) if direct_load_code == 0 else -1
    direct.release()
    direct_supported = direct_load_code == 0 and direct_init_code == 0
    if direct_supported:
        raise ReplayError(
            "Toolkit behavior changed: direct compiled-artifact simulation is now "
            "available; update replay to exercise that path explicitly"
        )

    with tempfile.TemporaryDirectory(prefix="himloco_domain_rknn_") as temporary:
        compatibility_path = Path(temporary) / "policy_compatible.onnx"
        rebuilt_path = Path(temporary) / "policy_rebuilt.rknn"
        conversion = prepare_rknn_compatible_onnx(onnx_path, compatibility_path)
        rknn = RKNN(verbose=False)
        try:
            if int(rknn.config(target_platform="rk3588")) != 0:
                raise ReplayError("rknn.config failed")
            if int(
                rknn.load_onnx(
                    model=str(compatibility_path),
                    inputs=["obs_history"],
                    input_size_list=[[1, OBSERVATION_SIZE]],
                )
            ) != 0:
                raise ReplayError("rknn.load_onnx failed")
            if int(rknn.build(do_quantization=False)) != 0:
                raise ReplayError("rknn.build failed")
            if int(rknn.export_rknn(str(rebuilt_path))) != 0:
                raise ReplayError("rknn.export_rknn failed")
            compiled_io = dict(_validate_compiled_io_contract(rebuilt_path))
            if int(rknn.init_runtime()) != 0:
                raise ReplayError("rknn.init_runtime(simulator) failed")
            outputs = []
            for observation in arrays["observations"]:
                result = rknn.inference(
                    inputs=[observation.reshape(1, -1)], data_format=["nchw"]
                )
                if result is None or len(result) != 1:
                    raise ReplayError("RKNN simulator returned an invalid output")
                outputs.append(
                    np.asarray(result[0], dtype=np.float32).reshape(ACTION_SIZE)
                )
        finally:
            rknn.release()
        rknn_actions = np.stack(outputs).astype(np.float32)
        rebuilt_sha = _sha256(rebuilt_path)

    arrays["rknn_actions"] = rknn_actions
    stats = _compute_stats(arrays["onnx_actions"], arrays["rknn_actions"])
    passed = bool(
        stats["action_abs_error"]["max"] <= MAX_ABS_TOLERANCE
        and stats["action_abs_error"]["mean"] <= MEAN_ABS_TOLERANCE
    )
    if not passed:
        raise ReplayError("domain rollout RKNN parity exceeded the accepted tolerances")
    _write_deterministic_npz(fixture_path, arrays)

    try:
        toolkit_version = importlib.metadata.version("rknn-toolkit2")
    except importlib.metadata.PackageNotFoundError:
        toolkit_version = "unknown"
    report["status"] = "replayed"
    report["fixture"] = {
        "path": fixture_path.name,
        "sha256": _sha256(fixture_path),
        "array_sha256": {
            name: _array_sha256(value) for name, value in arrays.items()
        },
    }
    report["replay"] = {
        "backend": "rknn_toolkit2_simulator",
        "toolkit_version": toolkit_version,
        "published_rknn_sha256": _sha256(rknn_path),
        "published_artifact_direct_simulator_supported": direct_supported,
        "published_artifact_probe": {
            "load_rknn_return_code": direct_load_code,
            "init_runtime_return_code": direct_init_code,
            "limitation": (
                "RKNN Toolkit2 1.6.0 simulator rejects execution after load_rknn; "
                "compiled artifact execution requires the RK3588 runtime"
            ),
        },
        "simulator_model_origin": (
            "hash-pinned source ONNX rebuilt in memory with the publication "
            "target, non-quantized setting, and reviewed opset transform"
        ),
        "rebuilt_rknn_sha256": rebuilt_sha,
        "compiled_io": compiled_io,
        "conversion": conversion,
        "fresh_onnxruntime_version": str(ort.__version__),
        "captured_onnx_replay_abs_error": _distribution(onnx_replay_error),
        "acceptance": {
            "max_abs_tolerance": MAX_ABS_TOLERANCE,
            "mean_abs_tolerance": MEAN_ABS_TOLERANCE,
            "passed": passed,
        },
        "statistics": stats,
        "board_runtime_verified": False,
    }
    _write_json(report_path, report)
    return report


def _verify(
    onnx_path: Path,
    rknn_path: Path,
    fixture_path: Path,
    report_path: Path,
) -> Mapping[str, Any]:
    import numpy as np
    import onnxruntime as ort

    arrays = _read_fixture(fixture_path)
    _validate_capture_arrays(arrays)
    if "rknn_actions" not in arrays or arrays["rknn_actions"].shape != (
        SAMPLE_COUNT,
        ACTION_SIZE,
    ):
        raise ReplayError("fixture has no valid RKNN replay outputs")
    report = json.loads(report_path.read_text(encoding="utf-8"))
    if report.get("status") != "replayed":
        raise ReplayError("domain replay report is incomplete")
    if report["fixture"]["sha256"] != _sha256(fixture_path):
        raise ReplayError("domain replay fixture hash differs from its report")
    expected_hashes = report["fixture"]["array_sha256"]
    for name, value in arrays.items():
        if expected_hashes.get(name) != _array_sha256(value):
            raise ReplayError(f"domain replay array hash mismatch: {name}")
    if report["provenance"]["source_onnx_sha256"] != _sha256(onnx_path):
        raise ReplayError("domain replay source ONNX hash differs")
    if report["replay"]["published_rknn_sha256"] != _sha256(rknn_path):
        raise ReplayError("domain replay published RKNN hash differs")
    session = ort.InferenceSession(str(onnx_path), providers=["CPUExecutionProvider"])
    fresh = np.asarray(
        session.run(["actions"], {"obs_history": arrays["observations"]})[0],
        dtype=np.float32,
    )
    if float(np.max(np.abs(fresh - arrays["onnx_actions"]))) > ONNX_REPLAY_TOLERANCE:
        raise ReplayError("domain rollout ONNX outputs are not reproducible")
    recomputed = _compute_stats(arrays["onnx_actions"], arrays["rknn_actions"])
    if recomputed != report["replay"]["statistics"]:
        raise ReplayError("domain replay statistics differ from the stored arrays")
    if not report["replay"]["acceptance"]["passed"]:
        raise ReplayError("domain replay report did not pass its tolerances")
    return report


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("capture", "replay", "verify"))
    parser.add_argument("--reference-root", type=Path, default=DEFAULT_REFERENCE_ROOT)
    parser.add_argument("--onnx", type=Path, default=DEFAULT_ONNX)
    parser.add_argument("--rknn", type=Path, default=DEFAULT_RKNN)
    parser.add_argument("--fixture", type=Path, default=DEFAULT_FIXTURE)
    parser.add_argument("--report", type=Path, default=DEFAULT_REPORT)
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    try:
        if args.mode == "capture":
            report = _capture(
                args.reference_root, args.onnx, args.fixture, args.report
            )
            print(
                f"Captured {report['simulation']['sample_count']} real MuJoCo policy "
                f"samples to {args.fixture}"
            )
        elif args.mode == "replay":
            report = _replay(args.onnx, args.rknn, args.fixture, args.report)
            stats = report["replay"]["statistics"]
            print(
                "RKNN domain replay passed: "
                f"max={stats['action_abs_error']['max']:.9g}, "
                f"mean={stats['action_abs_error']['mean']:.9g}, "
                f"p95={stats['action_abs_error']['p95']:.9g}, "
                f"p99={stats['action_abs_error']['p99']:.9g}"
            )
        else:
            report = _verify(args.onnx, args.rknn, args.fixture, args.report)
            print(
                f"Verified {report['simulation']['sample_count']} continuous domain "
                "rollout samples and stored parity statistics"
            )
        return 0
    except (ReplayError, OSError, ValueError, KeyError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
