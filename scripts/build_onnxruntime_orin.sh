#!/usr/bin/env bash
# Build a version-matched ARM64 ONNX Runtime CPU+CUDA bundle on NVIDIA Orin.
set -Eeuo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/platform.sh"

ORT_VERSION="1.31.1"
CMAKE_VERSION="3.31.10"
CMAKE_SHA256="a343c6294f770742904e6a6792e0956b5ff8212abfb63cac99237de2e210fa0f"
ORT_RELEASE_SHA256="5317505e2da99be65f8e2775ba3c2afd6d2961fd78aba1bd8f56159f48820c78"
WORK_ROOT="${ORT_BUILD_ROOT:-$HOME/.cache/sim2real/onnxruntime-$ORT_VERSION}"
INSTALL_ROOT="${ORT_INSTALL_ROOT:-/opt/onnxruntime-gpu-$ORT_VERSION}"
STABLE_INSTALL_ROOT="${ORT_STABLE_INSTALL_ROOT:-/opt/onnxruntime-gpu}"
DEPS_MIRROR_ROOT="${ORT_DEPS_MIRROR_ROOT:-$WORK_ROOT/deps-mirror}"
PARALLEL_JOBS="${ORT_BUILD_JOBS:-2}"
CUDA_HOME="${CUDA_HOME:-/usr/local/cuda}"
CUDNN_HOME="${CUDNN_HOME:-/usr}"
CUDNN_FRONTEND_PATCH="$SCRIPT_DIR/patches/cudnn_frontend-1.27.0-cuda-12.6.patch"
ORT_CUDA_BIT_CAST_PATCH="$SCRIPT_DIR/patches/onnxruntime-1.31.1-cuda-12.6-bit-cast.patch"
ORT_DISABLE_CONTRIB_FP16_PATCH="$SCRIPT_DIR/patches/onnxruntime-1.31.1-disable-contrib-fp16-conv.patch"

retry_git() {
  local attempt=1
  while (( attempt <= 5 )); do
    if git -c http.version=HTTP/1.1 "$@"; then
      return 0
    fi
    echo "WARN: Git operation failed (attempt $attempt/5); retrying..." >&2
    sleep $((attempt * 5))
    ((attempt += 1))
  done
  return 1
}

apply_patch_once() {
  local source_root="$1"
  local patch_file="$2"
  local target_file="$source_root/include/cudnn_frontend/experimental/attention_utils.h"
  local patched_condition="#if defined(CUDART_VERSION) && CUDART_VERSION < 12080"

  if [[ "$(grep -Fxc "$patched_condition" "$target_file")" -eq 2 ]]; then
    return 0
  fi
  if ! patch --batch --directory="$source_root" --strip=1 --forward --dry-run \
      <"$patch_file" >/dev/null; then
    echo "ERROR: compatibility patch does not apply cleanly: $patch_file" >&2
    exit 1
  fi
  patch --batch --directory="$source_root" --strip=1 --forward <"$patch_file"
}

apply_ort_cuda_bit_cast_patch() {
  local source_root="$1"
  local patch_file="$2"
  local target_file="$source_root/onnxruntime/core/providers/cuda/atomic/common.cuh"

  if [[ "$(grep -Fxc '      memcpy(&value, &result, sizeof(value));' "$target_file")" -eq 2 ]]; then
    return 0
  fi
  if ! patch --batch --directory="$source_root" --strip=1 --forward --dry-run \
      <"$patch_file" >/dev/null; then
    echo "ERROR: ONNX Runtime CUDA 12.6 patch does not apply cleanly: $patch_file" >&2
    exit 1
  fi
  patch --batch --directory="$source_root" --strip=1 --forward <"$patch_file"
}

apply_ort_disable_contrib_fp16_patch() {
  local source_root="$1"
  local patch_file="$2"
  local target_file="$source_root/cmake/onnxruntime_providers_cpu.cmake"

  if grep -Fq 'Keep its shared activation attribute parser.' "$target_file"; then
    return 0
  fi
  if ! patch --batch --directory="$source_root" --strip=1 --forward --dry-run \
      <"$patch_file" >/dev/null; then
    echo "ERROR: ONNX Runtime disabled-contrib FP16 patch does not apply cleanly: $patch_file" >&2
    exit 1
  fi
  patch --batch --directory="$source_root" --strip=1 --forward <"$patch_file"
}

if [[ "$(sim2real_platform)" != orin ]]; then
  echo "ERROR: this script must run on the NVIDIA Orin target." >&2
  exit 2
fi
if [[ "$(uname -m)" != aarch64 ]]; then
  echo "ERROR: the Orin ONNX Runtime bundle must be built natively on aarch64." >&2
  exit 2
fi
for command_name in git curl tar sha256sum g++ make patch; do
  command -v "$command_name" >/dev/null || {
    echo "ERROR: missing build command: $command_name" >&2
    exit 1
  }
done
if [[ ! -x "$CUDA_HOME/bin/nvcc" ]]; then
  echo "ERROR: nvcc is missing from $CUDA_HOME/bin." >&2
  echo "Install cuda-compiler-12-6 and cuda-libraries-dev-12-6 from the JetPack repository." >&2
  exit 1
fi
if [[ ! -f "$CUDNN_HOME/include/cudnn.h" &&
      ! -f "$CUDNN_HOME/include/aarch64-linux-gnu/cudnn.h" ]]; then
  echo "ERROR: cuDNN development headers are missing below $CUDNN_HOME/include." >&2
  echo "Install libcudnn9-dev-cuda-12 from the JetPack repository." >&2
  exit 1
fi
if [[ -e "$INSTALL_ROOT" ]]; then
  echo "ERROR: install destination already exists: $INSTALL_ROOT" >&2
  echo "Choose a new ORT_INSTALL_ROOT or remove the old destination after backing it up." >&2
  exit 1
fi
if [[ "$STABLE_INSTALL_ROOT" != "$INSTALL_ROOT" &&
      ( -e "$STABLE_INSTALL_ROOT" || -L "$STABLE_INSTALL_ROOT" ) &&
      ! -L "$STABLE_INSTALL_ROOT" ]]; then
  echo "ERROR: stable install path exists and is not a symbolic link: $STABLE_INSTALL_ROOT" >&2
  echo "Move or remove that old installation before updating the stable path." >&2
  exit 1
fi

mkdir -p "$WORK_ROOT/downloads" "$WORK_ROOT/build" "$DEPS_MIRROR_ROOT"
CMAKE_ARCHIVE="$WORK_ROOT/downloads/cmake-$CMAKE_VERSION-linux-aarch64.tar.gz"
CMAKE_ROOT="$WORK_ROOT/cmake-$CMAKE_VERSION-linux-aarch64"
if [[ ! -x "$CMAKE_ROOT/bin/cmake" ]]; then
  curl --fail --location --retry 5 \
    "https://github.com/Kitware/CMake/releases/download/v$CMAKE_VERSION/cmake-$CMAKE_VERSION-linux-aarch64.tar.gz" \
    --output "$CMAKE_ARCHIVE"
  printf '%s  %s\n' "$CMAKE_SHA256" "$CMAKE_ARCHIVE" | sha256sum --check
  tar -xzf "$CMAKE_ARCHIVE" -C "$WORK_ROOT"
fi

ORT_RELEASE_ARCHIVE="$WORK_ROOT/downloads/onnxruntime-linux-aarch64-$ORT_VERSION.tgz"
ORT_RELEASE_ROOT="$WORK_ROOT/onnxruntime-linux-aarch64-$ORT_VERSION"
if [[ ! -d "$ORT_RELEASE_ROOT/include" ]]; then
  curl --fail --location --retry 5 \
    "https://github.com/microsoft/onnxruntime/releases/download/v$ORT_VERSION/onnxruntime-linux-aarch64-$ORT_VERSION.tgz" \
    --output "$ORT_RELEASE_ARCHIVE"
  printf '%s  %s\n' "$ORT_RELEASE_SHA256" "$ORT_RELEASE_ARCHIVE" | sha256sum --check
  tar -xzf "$ORT_RELEASE_ARCHIVE" -C "$WORK_ROOT"
fi

SOURCE_ROOT="$WORK_ROOT/source"
if [[ ! -d "$SOURCE_ROOT/.git" ]]; then
  retry_git clone --branch "v$ORT_VERSION" --depth 1 \
    https://github.com/microsoft/onnxruntime.git "$SOURCE_ROOT"
else
  retry_git -C "$SOURCE_ROOT" fetch --depth 1 origin \
    "refs/tags/v$ORT_VERSION:refs/tags/v$ORT_VERSION"
  git -C "$SOURCE_ROOT" checkout --detach "v$ORT_VERSION"
fi
apply_ort_cuda_bit_cast_patch "$SOURCE_ROOT" "$ORT_CUDA_BIT_CAST_PATCH"
apply_ort_disable_contrib_fp16_patch "$SOURCE_ROOT" "$ORT_DISABLE_CONTRIB_FP16_PATCH"

ORT_CONFIGURE_ARGS=(
  --config Release \
  --build_dir "$WORK_ROOT/build" \
  --skip_tests \
  --skip_submodule_sync \
  --parallel "$PARALLEL_JOBS" \
  --no_telemetry \
  --disable_contrib_ops \
  --disable_generation_ops \
  --disable_cuda_nhwc_ops \
  --build_shared_lib \
  --compile_no_warning_as_error \
  --use_cuda \
  --cuda_home "$CUDA_HOME" \
  --cudnn_home "$CUDNN_HOME" \
  --cmake_path "$CMAKE_ROOT/bin/cmake" \
  --cmake_deps_mirror_dir "$DEPS_MIRROR_ROOT" \
  --cmake_extra_defines \
    CMAKE_CUDA_ARCHITECTURES=87 \
    onnxruntime_USE_FP4_QMOE=OFF \
    onnxruntime_USE_FLASH_ATTENTION=OFF \
    onnxruntime_USE_MEMORY_EFFICIENT_ATTENTION=OFF \
    onnxruntime_USE_TRT_FUSED_ATTENTION=OFF \
    onnxruntime_USE_FPA_INTB_GEMM=OFF \
    onnxruntime_USE_INT4_KV_CACHE=OFF \
    onnxruntime_USE_FP8_KV_CACHE=OFF \
    onnxruntime_BUILD_UNIT_TESTS=OFF
)

"$SOURCE_ROOT/build.sh" "${ORT_CONFIGURE_ARGS[@]}" --update

CUDNN_FRONTEND_SOURCE="$WORK_ROOT/build/Release/_deps/cudnn_frontend-src"
if [[ ! -f "$CUDNN_FRONTEND_SOURCE/include/cudnn_frontend/experimental/attention_utils.h" ]]; then
  echo "ERROR: cuDNN frontend source was not populated below $CUDNN_FRONTEND_SOURCE." >&2
  exit 1
fi
apply_patch_once "$CUDNN_FRONTEND_SOURCE" "$CUDNN_FRONTEND_PATCH"

"$SOURCE_ROOT/build.sh" \
  --config Release \
  --build_dir "$WORK_ROOT/build" \
  --build --skip_tests \
  --parallel "$PARALLEL_JOBS" \
  --cmake_path "$CMAKE_ROOT/bin/cmake"

RELEASE_ROOT="$WORK_ROOT/build/Release"
for library_name in \
    libonnxruntime.so \
    libonnxruntime_providers_shared.so \
    libonnxruntime_providers_cuda.so; do
  if [[ ! -e "$RELEASE_ROOT/$library_name" ]]; then
    echo "ERROR: build did not produce $RELEASE_ROOT/$library_name" >&2
    exit 1
  fi
done

STAGING_ROOT="$(mktemp -d "$WORK_ROOT/stage.XXXXXX")"
trap 'rm -rf "$STAGING_ROOT"' EXIT
cp -a "$ORT_RELEASE_ROOT/." "$STAGING_ROOT/"
cp -a "$RELEASE_ROOT/"libonnxruntime*.so* "$STAGING_ROOT/lib/"
printf '%s\n' "$ORT_VERSION" >"$STAGING_ROOT/VERSION_NUMBER"

sim2real_validate_orin_onnxruntime "$STAGING_ROOT" "$ORT_VERSION"
"$SCRIPT_DIR/check_onnxruntime_orin.sh" \
  "$STAGING_ROOT" \
  "$SCRIPT_DIR/../robot/ri_4530/policy/locomotion/trot/policy.onnx" \
  "$ORT_VERSION"

sudo mkdir -p "$(dirname "$INSTALL_ROOT")"
sudo cp -a "$STAGING_ROOT" "$INSTALL_ROOT"
sim2real_validate_orin_onnxruntime "$INSTALL_ROOT" "$ORT_VERSION"
if [[ "$STABLE_INSTALL_ROOT" != "$INSTALL_ROOT" ]]; then
  sudo mkdir -p "$(dirname "$STABLE_INSTALL_ROOT")"
  sudo ln -sfnT "$INSTALL_ROOT" "$STABLE_INSTALL_ROOT"
fi
sim2real_validate_orin_onnxruntime "$STABLE_INSTALL_ROOT" "$ORT_VERSION"

cat <<EOF
ONNX Runtime Orin bundle installed: $INSTALL_ROOT
Stable ONNX Runtime path: $STABLE_INSTALL_ROOT

Build the workspace with:
  ./scripts/build.sh
EOF
