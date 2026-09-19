#!/usr/bin/env python3
"""Inspect the current DreamWaQ ri_4438 observation/history contract."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

import numpy as np
import torch

TOOLS_DIR = Path(__file__).resolve().parent
REPO_DIR = TOOLS_DIR.parents[1]
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from dreamwaq2onnx import (  # noqa: E402
    EXPECTED_NUM_ACTIONS,
    EXPECTED_NUM_OBS,
    EXPECTED_NUM_OBS_HIST,
    DreamWaQFusedPolicy,
)


DEFAULT_ANGLES = np.array(
    [
        0.0, 0.9, -1.8,
        0.0, 0.9, -1.8,
        0.0, 0.9, -1.8,
        0.0, 0.9, -1.8,
    ],
    dtype=np.float32,
)
ACTION_SCALE = 0.15381525329142837
ANG_VEL_SCALE = 0.25
DOF_VEL_SCALE = 0.05
CMD_SCALE = np.array([2.0, 2.0, 0.25], dtype=np.float32)


def append_current(history: np.ndarray, current: np.ndarray) -> np.ndarray:
    return np.concatenate((history[EXPECTED_NUM_OBS:], current)).astype(
        np.float32, copy=False
    )


def build_observation(
    q: np.ndarray,
    dq: np.ndarray,
    previous_action: np.ndarray,
    command: np.ndarray,
) -> np.ndarray:
    observation = np.zeros(EXPECTED_NUM_OBS, dtype=np.float32)
    observation[0:3] = 0.0 * ANG_VEL_SCALE
    observation[3:6] = [0.0, 0.0, -1.0]
    observation[6:9] = command * CMD_SCALE
    observation[9:21] = q - DEFAULT_ANGLES
    observation[21:33] = dq * DOF_VEL_SCALE
    observation[33:45] = previous_action
    return np.clip(observation, -100.0, 100.0)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Run a standing-pose DreamWaQ observation diagnostic"
    )
    parser.add_argument(
        "--policy-dir",
        default=str(
            REPO_DIR.parent
            / "DreamWaQ"
            / "legged_gym"
            / "logs"
            / "rough_ri_4438"
            / "exported"
            / "policies"
        ),
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    policy_dir = Path(args.policy_dir).expanduser().resolve()
    if not policy_dir.is_dir():
        print(f"Policy directory not found: {policy_dir}")
        return 1

    model = DreamWaQFusedPolicy(policy_dir).eval()
    q = DEFAULT_ANGLES.copy()
    dq = np.zeros(EXPECTED_NUM_ACTIONS, dtype=np.float32)
    previous_action = np.zeros(EXPECTED_NUM_ACTIONS, dtype=np.float32)
    command = np.zeros(3, dtype=np.float32)
    history = np.zeros(EXPECTED_NUM_OBS * EXPECTED_NUM_OBS_HIST, dtype=np.float32)

    current = build_observation(q, dq, previous_action, command)
    history = append_current(history, current)
    with torch.inference_mode():
        action = model(torch.from_numpy(history).reshape(1, -1)).numpy()[0]

    target = action * ACTION_SCALE + DEFAULT_ANGLES
    print("Current DreamWaQ observation:")
    print(f"  shape={current.shape}")
    print(f"  ang_vel={current[0:3]}")
    print(f"  projected_gravity={current[3:6]}")
    print(f"  command={current[6:9]}")
    print(f"  dof_pos={current[9:21]}")
    print(f"  dof_vel={current[21:33]}")
    print(f"  previous_action={current[33:45]}")
    print(f"History shape={history.shape}, current frame is the last 45 values")
    print(f"Action={np.array2string(action, precision=5, suppress_small=True)}")
    print(f"Target={np.array2string(target, precision=5, suppress_small=True)}")

    actions = [action.astype(np.float32)]
    previous_action = action.astype(np.float32)
    q = target.astype(np.float32)
    for _ in range(49):
        current = build_observation(q, dq, previous_action, command)
        history = append_current(history, current)
        with torch.inference_mode():
            action = model(torch.from_numpy(history).reshape(1, -1)).numpy()[0]
        action = np.clip(action, -100.0, 100.0).astype(np.float32)
        actions.append(action.copy())
        previous_action = action
        q = action * ACTION_SCALE + DEFAULT_ANGLES

    actions = np.asarray(actions)
    print("50-step zero-command rollout with perfect joint tracking:")
    print(f"  first_action={actions[0]}")
    print(f"  last_action={actions[-1]}")
    print(f"  mean_hip_action={actions[:, 0::3].mean(axis=0)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
