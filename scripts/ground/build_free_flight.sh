#!/usr/bin/env bash
# Build the offline planner and controller replay with the workspace Python ABI.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
cmake -S free_flight -B build/free_flight -DCMAKE_BUILD_TYPE=Release \
  -DPython3_EXECUTABLE="$PWD/.venv/bin/python"
cmake --build build/free_flight --parallel "$(nproc)"
cmake -S trajectory_validation -B build/trajectory_validation -DCMAKE_BUILD_TYPE=Release \
  -DPython3_EXECUTABLE="$PWD/.venv/bin/python"
cmake --build build/trajectory_validation --parallel "$(nproc)"
