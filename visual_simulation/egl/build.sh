#!/usr/bin/env bash
# Build the optional EGL device renderer outside the production ROS overlay.
set -euo pipefail
cd "$(dirname "$0")/../.."
out=visual_simulation/local/egl
mkdir -p "$out"
.venv/bin/python -m visual_simulation.factory.dynamics --build
include="$(.venv/bin/python -c 'import sysconfig; print(sysconfig.get_path("include"))')"
g++ -std=c++17 -Wall -Wextra -fPIC -shared -O3 -fvisibility=hidden -I"$include" \
    visual_simulation/egl/device.cpp -o "$out/_warehouse.so" -lEGL -lGL
