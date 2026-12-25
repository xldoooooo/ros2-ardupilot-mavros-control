#!/usr/bin/env bash
# Prepare both Unreal presentation and native datasets on the Ubuntu source host.
set -euo pipefail
cd "$(dirname "$0")/../.."
root=${1:-"$PWD/visual_simulation/local/ue-farm"}
python=.venv/bin/python
"$python" -m pip install --only-binary=:all: embreex==4.4.0.post1 scipy
"$python" -m visual_simulation.factory.dynamics --build
for farm in fuyang jiande; do
    "$python" -m visual_simulation.ue.export --farm "$farm" --detail --output "$root"
    "$python" -m visual_simulation.ue.bake --folder "$root/$farm" \
        --output "$root/$farm/static.bin" >"$root/$farm/bake.json"
done

# Retain all the existing ten-stop acceptance criteria, including collision checks.
for rate in 30 60; do
    case_name=fuyang-crop-full
    if [[ $rate = 60 ]]; then case_name=fuyang-crop-60; fi
    "$python" -m visual_simulation.campaign cameras --only "$case_name" \
        | sed 's/backend: egl$/backend: ue/' >"$root/dual-$rate.yaml"
    grep -q 'backend: ue$' "$root/dual-$rate.yaml"
done
