from __future__ import annotations

import tempfile
from pathlib import Path
import sys
import unittest

import numpy as np


REPO_ROOT = Path(__file__).resolve().parents[3]
TOOLS_DIR = REPO_ROOT / "tools" / "flip_policy"
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from flip_model_contract import (  # noqa: E402
    ACTION_OUTPUT_NAME,
    FRAME_COUNT,
    load_reference_csv,
    load_reference_npz,
    extract_action_only_onnx,
    graph_input_dependencies,
    run_onnx_actions,
    validate_action_only_onnx,
    validate_source_onnx,
    write_reference_csv,
)


class FlipPolicyToolTests(unittest.TestCase):
    def test_reference_npz_contract_and_csv_round_trip(self) -> None:
        reference = load_reference_npz(REPO_ROOT / "temp" / "ri4438_backflip.npz")
        self.assertEqual(reference.frame_count, FRAME_COUNT)
        self.assertEqual(reference.quat_ref_wxyz.shape, (FRAME_COUNT, 4))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "reference.csv"
            write_reference_csv(reference, path)
            loaded = load_reference_csv(path, source_sha256=reference.source_sha256)
            np.testing.assert_allclose(loaded.q_ref, reference.q_ref, rtol=0.0, atol=1e-6)
            np.testing.assert_allclose(loaded.dq_ref, reference.dq_ref, rtol=0.0, atol=1e-6)
            np.testing.assert_allclose(loaded.quat_ref_wxyz, reference.quat_ref_wxyz, rtol=0.0, atol=1e-6)
            np.testing.assert_allclose(loaded.time, reference.time, rtol=0.0, atol=2e-6)

    def test_source_actions_depend_only_on_obs(self) -> None:
        contract = validate_source_onnx(REPO_ROOT / "temp" / "backflip.onnx")
        self.assertEqual(graph_input_dependencies(contract["model"], [ACTION_OUTPUT_NAME]), ("obs",))

    def test_action_only_extraction_matches_source(self) -> None:
        source = REPO_ROOT / "temp" / "backflip.onnx"
        with tempfile.TemporaryDirectory() as directory:
            action_only = Path(directory) / "flip_action.onnx"
            extract_action_only_onnx(source, action_only)
            validate_action_only_onnx(action_only)
            source_outputs = run_onnx_actions(source, (np.zeros((1, 69), dtype=np.float32),))
            action_outputs = run_onnx_actions(action_only, (np.zeros((1, 69), dtype=np.float32),))
            np.testing.assert_allclose(source_outputs[0], action_outputs[0], rtol=0.0, atol=2e-6)


if __name__ == "__main__":
    unittest.main()

