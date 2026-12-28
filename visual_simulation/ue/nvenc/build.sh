#!/usr/bin/env bash
# Build the Linux Vulkan/CUDA bridge locally, independently of UnrealBuildTool.
set -euo pipefail
cd "$(dirname "$0")/../../.."
v=visual_simulation
out="$v/local/ue-nvenc"
guard=(.venv/bin/python -B "$v/ue/StrawberrySim/Source/storage_guard.py")
token=$(cat /proc/sys/kernel/random/uuid)
nvcc="${CUDA_HOME:-/usr/local/cuda}/bin/nvcc"
include="${NV_CODEC_INCLUDE:-$v/local/egl/nvcodec/usr/include}"
[[ -f "$include/ffnvcodec/nvEncodeAPI.h" ]] || include=/usr/include
if [[ ! -x "$nvcc" || ! -f "$include/ffnvcodec/nvEncodeAPI.h" || ! -f /usr/include/vulkan/vulkan.h ]]; then
    echo "Need CUDA toolkit (CUDA_HOME), libvulkan-dev and libffmpeg-nvenc-dev (NV_CODEC_INCLUDE)." >&2
    exit 1
fi
"${guard[@]}" --claim "$token" --pid "$$" --write "$out" 160000000
trap '"${guard[@]}" --release "$token"' EXIT
mkdir -p "$out"
tmp=$(mktemp -d "$out/build.XXXXXXXX")
trap 'rm -f "$tmp/libFarmNvenc.so"; rmdir "$tmp" || true; "${guard[@]}" --release "$token"' EXIT
# Build for the local CUDA device. Do not put the runtime or driver into the UE package.
TMPDIR="$PWD/$tmp" "$nvcc" -O3 -std=c++17 -arch=native -shared -Xcompiler=-fPIC,-fvisibility=hidden \
    -I"$include" -I"$v/ue/StrawberrySim/Plugins/Strawberry/Source/Strawberry/Private" \
    "$v/ue/nvenc/bridge.cu" -lcuda -lvulkan -ldl -o "$tmp/libFarmNvenc.so"
mv "$tmp/libFarmNvenc.so" "$out/libFarmNvenc.so"
