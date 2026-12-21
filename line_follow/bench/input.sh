#!/usr/bin/env bash
# Private socket inherited from the disconnected consumer.
set -eo pipefail
root="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$root"
export PYTHONPATH="$root:$root/correction_service${PYTHONPATH:+:$PYTHONPATH}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec "$root/.venv/bin/python" -m line_follow.bench.play
