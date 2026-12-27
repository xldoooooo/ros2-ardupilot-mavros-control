#!/usr/bin/env bash
# Build the optional EGL device renderer outside the production ROS overlay.
set -euo pipefail
cd "$(dirname "$0")/../.."
out=visual_simulation/local/egl
mkdir -p "$out"
.venv/bin/python -m visual_simulation.factory.dynamics --build
include="$(.venv/bin/python -c 'import sysconfig; print(sysconfig.get_path("include"))')"
# A running SITL viewer may still map the previous module.
library="$(mktemp "$out/_warehouse.XXXXXXXX.so")"
trap 'rm -f "$library"' EXIT
g++ -std=c++17 -Wall -Wextra -fPIC -shared -O3 -fvisibility=hidden -I"$include" \
    visual_simulation/egl/device.cpp -o "$library" -lEGL -lGL -ldl
mv "$library" "$out/_warehouse.so"
