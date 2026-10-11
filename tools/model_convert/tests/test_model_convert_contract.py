from __future__ import annotations

import json
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock

import numpy as np
import onnx
from onnx import TensorProto, helper
import onnxruntime as ort
import yaml


REPO_ROOT = Path(__file__).resolve().parents[3]
MODEL_CONVERT_DIR = REPO_ROOT / "tools" / "model_convert"
POLICY_DIR = REPO_ROOT / "policy" / "himloco"
if str(MODEL_CONVERT_DIR) not in sys.path:
    sys.path.insert(0, str(MODEL_CONVERT_DIR))

import model_contract  # noqa: E402
import onnx2rknn  # noqa: E402


class ModelContractTests(unittest.TestCase):
    def test_policy_registry_and_shared_configs_form_one_coherent_bundle(self) -> None:
        policy_root = REPO_ROOT / "policy"
        documents = {
            path.name: yaml.safe_load(path.read_text(encoding="utf-8"))
            for path in sorted(policy_root.glob("*.yaml"))
        }
        registry = documents["registry.yaml"]
        self.assertEqual(registry["schema_version"], 1)
        self.assertEqual(registry["default_policy"], "himloco")
        entry = registry["policies"]["himloco"]
        self.assertEqual(entry["framework"], "rsl_rl")
        for field in ("config", "onnx_model", "runtime_model", "metadata"):
            artifact = policy_root / entry[field]
            self.assertTrue(artifact.is_file(), f"missing registry artifact: {artifact}")

        config = yaml.safe_load((policy_root / entry["config"]).read_text())
        metadata = yaml.safe_load((policy_root / entry["metadata"]).read_text())
        for field in (
            "contract_version",
            "policy_name",
            "input_name",
            "output_name",
            "input_shape",
            "output_shape",
            "single_observation_size",
            "history_length",
            "action_size",
            "history_order",
            "joint_order",
            "default_joint_position",
            "action_scale",
            "phase_period_seconds",
        ):
            self.assertEqual(config[field], metadata[field], field)

        hardware = documents["ri_4438_hardware.yaml"]
        self.assertEqual(hardware["joint_names"], config["joint_order"])
        # 电机编码器零位标定独立于训练使用的默认姿态。
        self.assertEqual(len(hardware["motor_zero_angles"]), len(config["joint_order"]))
        self.assertTrue(np.isfinite(hardware["motor_zero_angles"]).all())
        self.assertEqual(
            documents["safety.yaml"]["safety"]["expected_rl_hz"],
            1.0 / metadata["policy_dt_seconds"],
        )

        bindings = documents["devices.yaml"]["robot"]["Serial_Ports"]
        self.assertEqual([item["serial_id"] for item in bindings], [1, 2, 3, 4])
        self.assertEqual([item["role"] for item in bindings], ["FL", "FR", "RL", "RR"])
        self.assertTrue(
            all(item["port"].startswith("/dev/serial/by-") for item in bindings)
        )
        self.assertTrue(
            documents["devices.yaml"]["dev"].startswith(("/dev/input/by-id/", "/dev/input/js"))
        )

        for legacy in (
            REPO_ROOT / "src/quadruped_deploy/config/ri_4438.yaml",
            REPO_ROOT / "src/quadruped_deploy/config/ri_4438_hardware.yaml",
            REPO_ROOT / "src/quadruped_deploy/config/joy.yaml",
            REPO_ROOT / "src/quadruped_deploy/policy/policy1.rknn",
            REPO_ROOT / "src/quadruped_deploy/policy/policy2.rknn",
        ):
            self.assertFalse(legacy.exists(), f"legacy artifact remains: {legacy}")

    def test_repository_artifacts_are_hash_bound_and_contract_valid(self) -> None:
        onnx_path = POLICY_DIR / "policy.onnx"
        rknn_path = POLICY_DIR / "policy.rknn"
        metadata_path = POLICY_DIR / "metadata.yaml"
        contract = model_contract.validate_onnx(onnx_path)

        self.assertEqual(
            model_contract.sha256_file(onnx_path),
            model_contract.EXPECTED_ONNX_SHA256,
        )
        model_contract.validate_embedded_onnx_metadata(onnx_path)
        model_contract.validate_policy_config(POLICY_DIR / "config.yaml")
        metadata = model_contract.validate_metadata(
            metadata_path, onnx_path, rknn_path, contract
        )
        self.assertEqual(metadata["history_order"], "frame_major_current_first")
        self.assertEqual(metadata["training_history_order"], "frame_major_oldest_first")
        self.assertEqual(metadata["rknn_sha256"], model_contract.sha256_file(rknn_path))
        self.assertEqual(metadata["source_onnx_input_dtype"], "float32")
        self.assertEqual(metadata["source_onnx_output_dtype"], "float32")
        self.assertEqual(metadata["rknn_input_dtype"], "float16")
        self.assertEqual(metadata["rknn_output_dtype"], "float16")
        self.assertEqual(metadata["host_input_dtype"], "float32")
        self.assertEqual(metadata["requested_output_dtype"], "float32")
        self.assertEqual(metadata["action_size"], 12)
        self.assertFalse(metadata["board_runtime_verified"])

    def test_golden_vectors_pin_outputs_and_current_first_history(self) -> None:
        onnx_path = POLICY_DIR / "policy.onnx"
        inputs = model_contract.golden_inputs()
        frames = inputs["history_sentinel"].reshape(6, 47)
        np.testing.assert_allclose(
            frames[:, 0], np.asarray([0.10, 0.08, 0.06, 0.04, 0.02, 0.0])
        )
        outputs = model_contract.run_onnx_inference(onnx_path, inputs)
        fixture = model_contract.validate_golden_outputs(
            MODEL_CONVERT_DIR / "golden" / "himloco_golden.json",
            onnx_path,
            inputs,
            outputs,
        )
        self.assertEqual(fixture["onnx_input_history_order"], "frame_major_current_first")

    def test_reviewed_opset_transform_is_cpu_exact(self) -> None:
        source = POLICY_DIR / "policy.onnx"
        with tempfile.TemporaryDirectory() as directory:
            compatible = Path(directory) / "compatible.onnx"
            details = model_contract.prepare_rknn_compatible_onnx(source, compatible)
            transformed = onnx.load(str(compatible))
            reduce_nodes = [n for n in transformed.graph.node if n.op_type == "ReduceL2"]
            mul_nodes = [n for n in transformed.graph.node if n.op_type == "Mul"]
            reduce_sum_nodes = [
                n for n in transformed.graph.node if n.op_type == "ReduceSum"
            ]
            sqrt_nodes = [n for n in transformed.graph.node if n.op_type == "Sqrt"]
            min_nodes = [n for n in transformed.graph.node if n.op_type == "Min"]
            max_nodes = [n for n in transformed.graph.node if n.op_type == "Max"]
            sub_nodes = [n for n in transformed.graph.node if n.op_type == "Sub"]
            self.assertEqual(details["source_opset"], 18)
            self.assertEqual(details["compatibility_opset"], 18)
            self.assertEqual(
                details["compatibility_transform"],
                "reduce_l2_to_mul_reduce_sum_sqrt+min_to_sub_max_clamp",
            )
            self.assertEqual(len(reduce_nodes), 0)
            self.assertEqual(len(mul_nodes), 1)
            self.assertEqual(len(reduce_sum_nodes), 1)
            self.assertEqual(len(sqrt_nodes), 1)
            # 原附带的 1.6.0 运行库不支持 Min，因此送入转换器的观测裁剪图只能使用 Sub/Max 节点。
            self.assertEqual(len(min_nodes), 0)
            self.assertEqual(len(max_nodes), 2)
            self.assertEqual(len(sub_nodes), 3)
            reduce_sum_attributes = {
                item.name: helper.get_attribute_value(item)
                for item in reduce_sum_nodes[0].attribute
            }
            self.assertEqual(reduce_sum_attributes["keepdims"], 1)
            self.assertEqual(len(reduce_sum_nodes[0].input), 2)
            axes_constant = next(
                node
                for node in transformed.graph.node
                if node.op_type == "Constant"
                and node.output[0] == reduce_sum_nodes[0].input[1]
            )
            self.assertEqual(
                onnx.numpy_helper.to_array(
                    helper.get_attribute_value(axes_constant.attribute[0])
                ).tolist(),
                [-1],
            )
            inputs = model_contract.golden_inputs()
            stats = model_contract.compare_outputs(
                model_contract.run_onnx_inference(source, inputs),
                model_contract.run_onnx_inference(compatible, inputs),
                max_abs_tolerance=2.0e-6,
                mean_abs_tolerance=1.0e-6,
            )
            self.assertLessEqual(stats["max_abs_error"], 2.0e-6)

    def test_legacy_270_value_input_is_rejected(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "legacy.onnx"
            weights = helper.make_tensor(
                "weights", TensorProto.FLOAT, [270, 12], [0.0] * (270 * 12)
            )
            graph = helper.make_graph(
                [helper.make_node("MatMul", ["obs_history", "weights"], ["actions"])],
                "legacy",
                [helper.make_tensor_value_info("obs_history", TensorProto.FLOAT, [1, 270])],
                [helper.make_tensor_value_info("actions", TensorProto.FLOAT, [1, 12])],
                [weights],
            )
            onnx.save(helper.make_model(graph), str(path))
            with self.assertRaisesRegex(model_contract.ContractError, "expected 282"):
                model_contract.validate_onnx(path, run_checker=False)

    def test_direct_shell_dry_run_needs_no_onnx_or_rknn_import(self) -> None:
        result = subprocess.run(
            [str(MODEL_CONVERT_DIR / "convert_model.sh"), "--dry-run", "--force"],
            cwd=REPO_ROOT,
            text=True,
            capture_output=True,
            check=False,
            env={"PATH": "/usr/bin:/bin", "PYTHON_BIN": "/usr/bin/python3"},
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn(model_contract.EXPECTED_ONNX_SHA256, result.stdout)
        self.assertIn("policy/himloco/policy.rknn", result.stdout)

    def test_validate_only_cli_checks_existing_double_hash_binding(self) -> None:
        result = subprocess.run(
            [sys.executable, str(MODEL_CONVERT_DIR / "onnx2rknn.py"), "--validate-only"],
            cwd=REPO_ROOT,
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("Validated existing RKNN/metadata hash binding", result.stdout)


class _FakeRKNN:
    instance = None

    def __init__(self, verbose: bool = False):
        del verbose
        type(self).instance = self
        self.calls = []
        self.session = ort.InferenceSession(
            str(POLICY_DIR / "policy.onnx"), providers=["CPUExecutionProvider"]
        )

    def config(self, **kwargs):
        self.calls.append(("config", kwargs))
        return 0

    def load_onnx(self, **kwargs):
        self.calls.append(("load_onnx", kwargs))
        return 0

    def build(self, **kwargs):
        self.calls.append(("build", kwargs))
        return 0

    def export_rknn(self, path: str):
        self.calls.append(("export_rknn", path))
        Path(path).write_bytes(
            b'{"obs_history": {"dtype": "float16"}}\n'
            b'{"actions": {"dtype": "float16"}}'
        )
        return 0

    def init_runtime(self):
        self.calls.append(("init_runtime",))
        return 0

    def inference(self, inputs, data_format):
        self.calls.append(("inference", data_format))
        return [self.session.run(["actions"], {"obs_history": inputs[0]})[0]]

    def release(self):
        self.calls.append(("release",))


class ConversionWorkflowTests(unittest.TestCase):
    def test_fake_toolkit_conversion_publishes_only_after_parity(self) -> None:
        source = POLICY_DIR / "policy.onnx"
        contract = model_contract.validate_onnx(source)
        args = SimpleNamespace(
            target="rk3588",
            max_abs_tolerance=0.02,
            mean_abs_tolerance=0.01,
        )
        with tempfile.TemporaryDirectory() as directory:
            compatible = Path(directory) / "compatible.onnx"
            output = Path(directory) / "policy.rknn"
            metadata = Path(directory) / "metadata.yaml"
            with mock.patch.object(
                onnx2rknn,
                "_load_rknn_class",
                return_value=(_FakeRKNN, "1.6.0+test"),
            ):
                conversion, parity = onnx2rknn._convert(
                    args, source, compatible, output, metadata, contract
                )
            self.assertTrue(compatible.is_file())
            self.assertIn(b'"dtype": "float16"', output.read_bytes())
            self.assertLessEqual(
                conversion["onnx_compatibility_max_abs_error"], 2.0e-6
            )
            self.assertEqual(parity["max_abs_error"], 0.0)
            self.assertEqual(conversion["rknn_input_dtype"], "float16")
            self.assertEqual(conversion["rknn_output_dtype"], "float16")
            generated = model_contract.validate_metadata(
                metadata, source, output, contract
            )
            self.assertEqual(generated["rknn_sha256"], model_contract.sha256_file(output))
            load_call = next(
                call for call in _FakeRKNN.instance.calls if call[0] == "load_onnx"
            )
            self.assertEqual(load_call[1]["inputs"], ["obs_history"])
            self.assertEqual(load_call[1]["input_size_list"], [[1, 282]])
            self.assertEqual(_FakeRKNN.instance.calls[-1], ("release",))


if __name__ == "__main__":
    unittest.main()
