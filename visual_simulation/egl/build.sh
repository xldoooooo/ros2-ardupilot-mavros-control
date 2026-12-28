#!/usr/bin/env bash
# Build the optional EGL device renderer outside the production ROS overlay.
set -euo pipefail
cd "$(dirname "$0")/../.."
out=visual_simulation/local/egl
flags=()
case "${1:-}" in
    --nvenc)
        flags+=(-DSTRAWBERRY_NVENC)
        if [[ -f "$out/nvcodec/usr/include/ffnvcodec/nvEncodeAPI.h" ]]; then
            flags+=("-I$out/nvcodec/usr/include")
        elif [[ ! -f /usr/include/ffnvcodec/nvEncodeAPI.h ]]; then
            echo 'NVENC needs libffmpeg-nvenc-dev. See visual_simulation/egl/README.md' >&2
            exit 1
        fi ;;
    "") ;;
    *) echo "Usage: $0 [--nvenc]" >&2; exit 1 ;;
esac
guard=(.venv/bin/python -B visual_simulation/ue/StrawberrySim/Source/storage_guard.py)
token=$(cat /proc/sys/kernel/random/uuid)
"${guard[@]}" --claim "$token" --pid "$$" --write "$out" 64000000
trap '"${guard[@]}" --release "$token"' EXIT
mkdir -p "$out"
.venv/bin/python -m visual_simulation.factory.dynamics --build
include="$(.venv/bin/python -c 'import sysconfig; print(sysconfig.get_path("include"))')"
# A running SITL viewer may still map the previous module.
library="$(mktemp "$out/_warehouse.XXXXXXXX.so")"
trap 'rm -f "$library"; "${guard[@]}" --release "$token"' EXIT
g++ -std=c++17 -Wall -Wextra -fPIC -shared -O3 -fvisibility=hidden -I"$include" "${flags[@]}" \
    visual_simulation/egl/device.cpp -o "$library" -lEGL -lGL -ldl
mv "$library" "$out/_warehouse.so"
