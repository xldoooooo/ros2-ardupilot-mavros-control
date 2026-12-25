#!/usr/bin/env bash
# Prepare both Unreal presentation and native datasets on the Ubuntu source host.
set -euo pipefail
cd "$(dirname "$0")/../.."
root=${1:-"$PWD/visual_simulation/local/ue-farm"}
scope=${2:-full}
if [[ "$scope" != "sample" && "$scope" != "full" ]]; then
    echo 'Usage: prepare.sh OUTPUT [sample|full]' >&2
    exit 2
fi
python=.venv/bin/python
"$python" -m pip install --only-binary=:all: embreex==4.4.0.post1 scipy
"$python" -m visual_simulation.factory.dynamics --build
# Keep the dimmable transport solve and the physical rect lights on the same falloff.
reflection=(--canopy --throw 4.2 --inner-throw 2.4)
if [[ "$scope" = "sample" ]]; then
    "$python" -m visual_simulation.ue.export --sample --output "$root"
    "$python" -m visual_simulation.ue.bounce --folder "$root/fuyang/sample" "${reflection[@]}"
    exit 0
fi
for farm in fuyang jiande; do
    "$python" -m visual_simulation.ue.export --farm "$farm" --detail --output "$root"
    "$python" -m visual_simulation.ue.bounce --folder "$root/$farm/detail" "${reflection[@]}"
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
