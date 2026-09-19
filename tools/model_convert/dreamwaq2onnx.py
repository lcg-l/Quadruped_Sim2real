#!/usr/bin/env python3
"""Export the current DreamWaQ RI-4438 policy bundle as one ONNX model."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import pickle
import sys

import torch


EXPECTED_ROBOT = "ri_4438"
EXPECTED_NUM_OBS = 45
EXPECTED_NUM_OBS_HIST = 5
EXPECTED_INPUT_DIM = EXPECTED_NUM_OBS * EXPECTED_NUM_OBS_HIST
EXPECTED_NUM_ACTIONS = 12
MODEL_FILES = (
    "actor_dwaq.pt",
    "encoder_dwaq.pt",
    "latent_mu_dwaq.pt",
    "latent_var_dwaq.pt",
    "vel_mu_dwaq.pt",
    "vel_var_dwaq.pt",
)


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as file:
        for chunk in iter(lambda: file.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _load_bundle_metadata(policy_dir: Path) -> dict:
    manifest_path = policy_dir / "manifest.json"
    parameters_path = policy_dir / "parameters.pkl"
    if not manifest_path.is_file() or not parameters_path.is_file():
        raise FileNotFoundError(
            f"DreamWaQ bundle must contain manifest.json and parameters.pkl: {policy_dir}"
        )

    with manifest_path.open("r", encoding="utf-8") as file:
        manifest = json.load(file)
    if (
        manifest.get("format") != "dreamwaq-policy-bundle"
        or manifest.get("version") != 1
        or manifest.get("robot") != EXPECTED_ROBOT
    ):
        raise ValueError(
            "Only the current DreamWaQ ri_4438 policy bundle is supported; "
            f"got format={manifest.get('format')!r}, version={manifest.get('version')!r}, "
            f"robot={manifest.get('robot')!r}"
        )

    declared_hashes = manifest.get("files")
    if not isinstance(declared_hashes, dict):
        raise ValueError(f"DreamWaQ manifest has no file hashes: {manifest_path}")
    for filename in MODEL_FILES + ("parameters.pkl",):
        path = policy_dir / filename
        if not path.is_file():
            raise FileNotFoundError(f"Missing DreamWaQ bundle file: {path}")
        expected_hash = declared_hashes.get(filename)
        if not expected_hash:
            raise ValueError(f"DreamWaQ manifest has no hash for {filename}")
        if _sha256(path) != expected_hash:
            raise ValueError(f"DreamWaQ bundle hash mismatch: {filename}")

    with parameters_path.open("rb") as file:
        parameters = pickle.load(file)
    if not isinstance(parameters, dict) or parameters.get("robot") != EXPECTED_ROBOT:
        raise ValueError(f"Invalid DreamWaQ parameters snapshot: {parameters_path}")

    cfg = parameters.get("Cfg", {})
    env_cfg = cfg.get("env", {})
    if (
        env_cfg.get("num_observations") != EXPECTED_NUM_OBS
        or env_cfg.get("num_obs_hist") != EXPECTED_NUM_OBS_HIST
        or env_cfg.get("num_actions") != EXPECTED_NUM_ACTIONS
    ):
        raise ValueError(
            "DreamWaQ bundle dimensions do not match the deployment contract: "
            f"obs={env_cfg.get('num_observations')}, "
            f"history={env_cfg.get('num_obs_hist')}, "
            f"actions={env_cfg.get('num_actions')}"
        )
    return manifest


class DreamWaQFusedPolicy(torch.nn.Module):
    """Fuse CENet and actor inference into the single RKNN graph."""

    def __init__(self, policy_dir: Path) -> None:
        super().__init__()
        self.encoder = torch.jit.load(
            str(policy_dir / "encoder_dwaq.pt"), map_location="cpu"
        ).eval()
        self.latent_mu = torch.jit.load(
            str(policy_dir / "latent_mu_dwaq.pt"), map_location="cpu"
        ).eval()
        self.vel_mu = torch.jit.load(
            str(policy_dir / "vel_mu_dwaq.pt"), map_location="cpu"
        ).eval()
        self.actor = torch.jit.load(
            str(policy_dir / "actor_dwaq.pt"), map_location="cpu"
        ).eval()

    def forward(self, history: torch.Tensor) -> torch.Tensor:
        current_observation = history[:, -EXPECTED_NUM_OBS:]
        encoded = self.encoder(history)
        velocity = self.vel_mu(encoded)
        latent = self.latent_mu(encoded)
        actor_input = torch.cat((velocity, latent, current_observation), dim=1)
        return self.actor(actor_input)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Export the DreamWaQ ri_4438 policy bundle to ONNX"
    )
    parser.add_argument(
        "--policy-dir",
        required=True,
        help="DreamWaQ exported policy directory containing manifest.json",
    )
    parser.add_argument("--onnx", required=True, help="Output ONNX path")
    parser.add_argument("--opset", type=int, default=11, help="ONNX opset version")
    parser.add_argument(
        "--skip-verify",
        action="store_true",
        help="Skip the optional onnx.checker verification",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    policy_dir = Path(args.policy_dir).expanduser().resolve()
    onnx_path = Path(args.onnx).expanduser().resolve()

    if not policy_dir.is_dir():
        print(f"Error: DreamWaQ policy directory not found: {policy_dir}")
        return 1

    try:
        manifest = _load_bundle_metadata(policy_dir)
        model = DreamWaQFusedPolicy(policy_dir).eval()
    except Exception as exc:
        print(f"Error: cannot load DreamWaQ policy bundle: {exc}")
        return 1

    onnx_path.parent.mkdir(parents=True, exist_ok=True)
    dummy_input = torch.zeros(
        1, EXPECTED_INPUT_DIM, dtype=torch.float32
    )

    with torch.inference_mode():
        reference_output = model(dummy_input)
        traced_model = torch.jit.trace(model, dummy_input, strict=True).eval()
        traced_output = traced_model(dummy_input)

    if tuple(reference_output.shape) != (1, EXPECTED_NUM_ACTIONS):
        print(
            "Error: fused policy returned "
            f"{tuple(reference_output.shape)}, expected (1, {EXPECTED_NUM_ACTIONS})"
        )
        return 1

    trace_error = torch.max(torch.abs(reference_output - traced_output)).item()
    if trace_error > 1e-6:
        print(f"Error: traced policy changed output, max error={trace_error:.3e}")
        return 1

    print(
        f"DreamWaQ bundle: robot={manifest['robot']} "
        f"checkpoint={manifest.get('checkpoint')}"
    )
    print(f"Input:  [1, {EXPECTED_NUM_OBS_HIST}, {EXPECTED_NUM_OBS}] flattened")
    print(f"Output: [1, {EXPECTED_NUM_ACTIONS}]")
    print(f"--> Exporting fused ONNX: {onnx_path}")
    try:
        torch.onnx.export(
            traced_model,
            dummy_input,
            str(onnx_path),
            export_params=True,
            opset_version=args.opset,
            do_constant_folding=True,
            input_names=["input"],
            output_names=["output"],
        )
    except Exception as exc:
        print(
            "Error: ONNX export failed. Install the ONNX Python package in the "
            f"selected environment: {exc}"
        )
        return 1

    if args.skip_verify:
        print("ONNX checker skipped")
        return 0

    try:
        import onnx

        onnx_model = onnx.load(str(onnx_path))
        onnx.checker.check_model(onnx_model)
        print("ONNX model verified")
    except ImportError:
        print("Warning: onnx package is not installed; export completed without checker")
    except Exception as exc:
        print(f"Error: ONNX verification failed: {exc}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
