#!/usr/bin/env bash
# Build only the offline preview library with the workspace Python ABI.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
cmake -S free_flight -B build/free_flight -DCMAKE_BUILD_TYPE=Release \
  -DPython3_EXECUTABLE="$PWD/.venv/bin/python"
cmake --build build/free_flight --parallel "$(nproc)"
