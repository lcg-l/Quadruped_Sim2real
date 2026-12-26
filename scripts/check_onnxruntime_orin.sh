#!/usr/bin/env bash
# Validate an Orin ONNX Runtime bundle with real CPU and CUDA model inference.
set -Eeuo pipefail

if [[ $# -lt 2 || $# -gt 3 ]]; then
  echo "Usage: $0 ONNXRUNTIME_ROOT MODEL_ONNX [EXPECTED_VERSION]" >&2
  exit 2
fi

RUNTIME_ROOT="$(realpath "$1")"
MODEL_PATH="$(realpath "$2")"
EXPECTED_VERSION="${3:-$(tr -d '[:space:]' <"$RUNTIME_ROOT/VERSION_NUMBER")}"
PROBE_ROOT="$(mktemp -d)"
trap 'rm -rf "$PROBE_ROOT"' EXIT

cat >"$PROBE_ROOT/onnxruntime_probe.cpp" <<'CPP'
#include <onnxruntime_cxx_api.h>

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

void runProbe(const std::string& model_path, const bool cuda, const int run_count)
{
    Ort::Env env(ORT_LOGGING_LEVEL_WARNING, cuda ? "orin_cuda_probe" : "orin_cpu_probe");
    Ort::SessionOptions options;
    options.SetExecutionMode(ORT_SEQUENTIAL);
    options.SetIntraOpNumThreads(1);
    options.SetInterOpNumThreads(1);
    options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    if (cuda) {
        OrtCUDAProviderOptions cuda_options{};
        cuda_options.device_id = 0;
        options.AppendExecutionProvider_CUDA(cuda_options);
    }

    Ort::Session session(env, model_path.c_str(), options);
    Ort::AllocatorWithDefaultOptions allocator;
    auto input_name = session.GetInputNameAllocated(0, allocator);
    auto output_name = session.GetOutputNameAllocated(0, allocator);
    auto input_shape = session.GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
    std::size_t input_count = 1U;
    for (std::int64_t& dimension : input_shape) {
        if (dimension < 1) dimension = 1;
        input_count *= static_cast<std::size_t>(dimension);
    }

    std::vector<float> input(input_count, 0.0F);
    Ort::MemoryInfo memory_info = Ort::MemoryInfo::CreateCpu(
        OrtArenaAllocator, OrtMemTypeDefault);
    Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
        memory_info, input.data(), input.size(), input_shape.data(), input_shape.size());
    const char* input_names[] = {input_name.get()};
    const char* output_names[] = {output_name.get()};
    for (int run = 0; run < run_count; ++run) {
        auto outputs = session.Run(Ort::RunOptions{nullptr}, input_names, &input_tensor,
                                   1U, output_names, 1U);
        if (outputs.size() != 1U || !outputs.front().IsTensor()) {
            throw std::runtime_error("inference returned an invalid output");
        }
        const auto info = outputs.front().GetTensorTypeAndShapeInfo();
        const float* values = outputs.front().GetTensorData<float>();
        for (std::size_t index = 0U; index < info.GetElementCount(); ++index) {
            if (!std::isfinite(values[index])) {
                throw std::runtime_error("inference returned a non-finite value");
            }
        }
    }
}

}  // namespace

int main(int argc, char** argv)
{
    if (argc != 4) return 2;
    const std::string expected_version = argv[1];
    const std::string actual_version = OrtGetApiBase()->GetVersionString();
    if (actual_version != expected_version) {
        std::cerr << "runtime version mismatch: expected " << expected_version
                  << ", loaded " << actual_version << '\n';
        return 3;
    }
    const std::string model_path = argv[2];
    const int cpu_runs = std::atoi(argv[3]);
    runProbe(model_path, false, cpu_runs);
    runProbe(model_path, true, 1);
    std::cout << "ONNX Runtime " << actual_version
              << " passed " << cpu_runs << " CPU runs and one CUDA run\n";
    return 0;
}
CPP

g++ -std=c++17 -O2 \
  -I"$RUNTIME_ROOT/include" \
  "$PROBE_ROOT/onnxruntime_probe.cpp" \
  -L"$RUNTIME_ROOT/lib" -lonnxruntime \
  -Wl,-rpath,"$RUNTIME_ROOT/lib" \
  -o "$PROBE_ROOT/onnxruntime_probe"

LD_LIBRARY_PATH="$RUNTIME_ROOT/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
  "$PROBE_ROOT/onnxruntime_probe" "$EXPECTED_VERSION" "$MODEL_PATH" 1000
