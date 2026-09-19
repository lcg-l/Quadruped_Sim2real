#!/usr/bin/env python3
"""Export the current DreamWaQ RI-4438 policy files as one ONNX model."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

import torch


EXPECTED_NUM_OBS = 45
EXPECTED_NUM_OBS_HIST = 5
EXPECTED_INPUT_DIM = EXPECTED_NUM_OBS * EXPECTED_NUM_OBS_HIST
EXPECTED_NUM_ACTIONS = 12
REPO_DIR = Path(__file__).resolve().parents[2]
DEFAULT_POLICY_DIR = REPO_DIR / "pt"
REQUIRED_MODEL_FILES = (
    "actor_dwaq.pt",
    "encoder_dwaq.pt",
    "latent_mu_dwaq.pt",
    "vel_mu_dwaq.pt",
)


def _check_required_model_files(policy_dir: Path) -> None:
    missing = [
        filename
        for filename in REQUIRED_MODEL_FILES
        if not (policy_dir / filename).is_file()
    ]
    if missing:
        raise FileNotFoundError(
            "DreamWaQ policy directory is missing required TorchScript files: "
            + ", ".join(missing)
        )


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
        description="Export the DreamWaQ ri_4438 policy files to ONNX"
    )
    parser.add_argument(
        "--policy-dir",
        default=str(DEFAULT_POLICY_DIR),
        help=(
            "Directory containing actor_dwaq.pt, encoder_dwaq.pt, "
            "latent_mu_dwaq.pt and vel_mu_dwaq.pt"
        ),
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
        _check_required_model_files(policy_dir)
        model = DreamWaQFusedPolicy(policy_dir).eval()
    except Exception as exc:
        print(f"Error: cannot load DreamWaQ policy files: {exc}")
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

    print(f"DreamWaQ policy files: {policy_dir}")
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
