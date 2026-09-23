from __future__ import annotations

import json
from pathlib import Path
import sys
import unittest

import numpy as np
import onnxruntime as ort


REPO_ROOT = Path(__file__).resolve().parents[3]
MODEL_CONVERT_DIR = REPO_ROOT / "tools" / "model_convert"
POLICY_DIR = REPO_ROOT / "policy" / "himloco"
if str(MODEL_CONVERT_DIR) not in sys.path:
    sys.path.insert(0, str(MODEL_CONVERT_DIR))

import domain_replay  # noqa: E402


FIXTURE = MODEL_CONVERT_DIR / "golden" / "himloco_domain_rollout.npz"
REPORT = MODEL_CONVERT_DIR / "golden" / "himloco_domain_replay_report.json"


class DomainReplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.arrays = domain_replay._read_fixture(FIXTURE)
        cls.report = json.loads(REPORT.read_text(encoding="utf-8"))

    def test_fixture_is_hash_bound_to_real_reference_rollout(self) -> None:
        self.assertEqual(self.report["status"], "replayed")
        provenance = self.report["provenance"]
        self.assertEqual(provenance["kind"], "headless_mujoco_sim2sim_rollout")
        self.assertFalse(provenance["synthetic"])
        self.assertEqual(
            provenance["source_onnx_sha256"], domain_replay.EXPECTED_ONNX_SHA256
        )
        self.assertEqual(
            self.report["fixture"]["sha256"], domain_replay._sha256(FIXTURE)
        )
        for name, value in self.arrays.items():
            self.assertEqual(
                self.report["fixture"]["array_sha256"][name],
                domain_replay._array_sha256(value),
            )

    def test_rollout_is_continuous_current_first_and_structured(self) -> None:
        domain_replay._validate_capture_arrays(self.arrays)
        observations = self.arrays["observations"]
        frames = observations.reshape(512, 6, 47)
        np.testing.assert_array_equal(frames[1:, 1:], frames[:-1, :-1])
        self.assertGreater(
            float(
                np.linalg.norm(
                    self.arrays["base_positions"][-1]
                    - self.arrays["base_positions"][0]
                )
            ),
            0.5,
        )
        for segment in domain_replay.COMMAND_SCHEDULE:
            requested = self.arrays["requested_commands"][
                int(segment["start"]):int(segment["end"])
            ]
            expected = np.broadcast_to(
                np.asarray(segment["command"], dtype=np.float32), requested.shape
            )
            np.testing.assert_allclose(requested, expected, rtol=0.0, atol=1e-7)

    def test_captured_actions_replay_through_source_onnx(self) -> None:
        session = ort.InferenceSession(
            str(POLICY_DIR / "policy.onnx"), providers=["CPUExecutionProvider"]
        )
        actual = session.run(
            ["actions"], {"obs_history": self.arrays["observations"]}
        )[0]
        np.testing.assert_allclose(
            actual,
            self.arrays["onnx_actions"],
            rtol=0.0,
            atol=domain_replay.ONNX_REPLAY_TOLERANCE,
        )

    def test_rknn_replay_statistics_and_joint_mapping_are_reproducible(self) -> None:
        replay = self.report["replay"]
        self.assertFalse(replay["published_artifact_direct_simulator_supported"])
        self.assertFalse(replay["board_runtime_verified"])
        self.assertEqual(
            replay["published_rknn_sha256"],
            domain_replay._sha256(POLICY_DIR / "policy.rknn"),
        )
        recomputed = domain_replay._compute_stats(
            self.arrays["onnx_actions"], self.arrays["rknn_actions"]
        )
        self.assertEqual(recomputed, replay["statistics"])
        self.assertTrue(replay["acceptance"]["passed"])
        self.assertLessEqual(
            recomputed["action_abs_error"]["max"],
            replay["acceptance"]["max_abs_tolerance"],
        )
        self.assertLessEqual(
            recomputed["action_abs_error"]["mean"],
            replay["acceptance"]["mean_abs_tolerance"],
        )
        expected_targets = np.asarray(domain_replay.DEFAULT_JOINT_POSITION) + np.asarray(
            domain_replay.ACTION_SCALE
        ) * self.arrays["onnx_actions"]
        np.testing.assert_allclose(
            expected_targets, self.arrays["joint_targets"], rtol=0.0, atol=2e-7
        )


if __name__ == "__main__":
    unittest.main()
