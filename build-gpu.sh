#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CXX="${CXX:-g++}"
NVCC="${NVCC:-nvcc}"
OUT="${1:-$ROOT/bin/cavity-packer-gpu}"
mkdir -p "$ROOT/bin" "$ROOT/.build-tmp/gpu"
TMP="$ROOT/.build-tmp/gpu"
CUDA_HOME="${CUDA_HOME:-/usr/local/cuda}"

HOST_FLAGS=(-std=c++20 -O3 -DNDEBUG -pthread -DPACKER_ENABLE_GPU_VALIDATION)
NVCC_FLAGS=(-std=c++20 -O3 -DNDEBUG -Xcompiler=-pthread -DPACKER_ENABLE_GPU_VALIDATION --expt-relaxed-constexpr -arch=sm_89 -I"$ROOT/src")

echo "building host object"
"$CXX" "${HOST_FLAGS[@]}" -I"$ROOT/src" -c "$ROOT/src/main.cpp" -o "$TMP/main-gpu.o"
echo "building CUDA object"
"$NVCC" "${NVCC_FLAGS[@]}" -c "$ROOT/src/gpu_candidate_validation.cu" -o "$TMP/gpu_candidate_validation.o"
echo "linking $OUT"
"$CXX" -std=c++20 -O3 -pthread "$TMP/main-gpu.o" "$TMP/gpu_candidate_validation.o" \
    -L"$CUDA_HOME/lib64" -Wl,-rpath,"$CUDA_HOME/lib64" -lcudart -o "$OUT"
echo "built $OUT"
