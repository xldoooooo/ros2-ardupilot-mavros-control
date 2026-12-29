#!/usr/bin/env bash
# The supervisor owns a single process and a private socket on stdin.
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
cd "$root"
source "$root/scripts/lib/runtime_common.bash"
runtime_camera_pythonpath "$root"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec "$root/.venv/bin/python" -m line_follow.worker
