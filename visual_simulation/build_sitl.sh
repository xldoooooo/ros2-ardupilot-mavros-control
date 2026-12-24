#!/usr/bin/env bash
# Build only the tested local flight, calibration and bridge packages in a fresh snapshot.
# A separate prefix keeps field environments and in-progress ABI changes out of the run.
set -eo pipefail
cd "$(dirname "$0")/.."
project="$PWD"
mkdir -p visual_simulation/local
stack="$(mktemp -d "$project/visual_simulation/local/stack-XXXXXXXX")"
revision="$(git rev-parse --verify "${1:-HEAD}^{commit}")"
extra=()
packages=(onboard_control correction_native extnav_bridge)
if [[ ${VISUAL_SIM_AVOIDANCE:-0} == 1 ]]; then
    planner="$(realpath "${AVOIDANCE_WORKSPACE:-$project/../dyn_small_obs_avoidance-ros2}")"
    packages+=(avoidance_bridge)
    extra+=("AVOIDANCE_WORKSPACE=$planner")
    printf '%s\n' "$planner" > "$stack/planner-root"
fi
if [[ ${2:-} == --tag-search ]]; then
    # A fresh cache per snapshot keeps this optional comparison out of production builds.
    echo 'set(TAG_SEARCH_EXPERIMENT ON CACHE BOOL "Isolated SITL only")' > "$stack/experiment.cmake"
    extra+=("CMAKE_TOOLCHAIN_FILE=$stack/experiment.cmake")
elif [[ $# -gt 1 ]]; then
    echo "Usage: $0 [revision [--tag-search]]" >&2
    exit 2
fi
printf 'Building %s in %s\n' "$revision" "$stack"
git archive "$revision" src correction_service config/aircraft/simulation \
    config/aircraft/uav002/correction/general_settings.yaml project_configuration.py \
    ground_station_core video_service tests/build_native.sh | tar -xf - -C "$stack"
if git cat-file -e "$revision:line_follow/worker.py" 2>/dev/null; then
    git archive "$revision" line_follow | tar -xf - -C "$stack"
fi
if git cat-file -e "$revision:scripts/diagnostics/record_downcam.py" 2>/dev/null; then
    git archive "$revision" scripts/diagnostics/record_downcam.py | tar -xf - -C "$stack"
fi
printf '%s\n' "$revision" > "$stack/revision"
ln -s "$project/.venv" "$stack/.venv"
cd "$stack"
env -i HOME="$HOME" PATH=/usr/local/bin:/usr/bin:/bin USER="$USER" LANG=C.UTF-8 "${extra[@]}" \
    bash tests/build_native.sh --packages "${packages[@]}"
if [[ ${2:-} == --tag-search ]]; then
    grep -qx 'TAG_SEARCH_EXPERIMENT:BOOL=ON' build/onboard_control/CMakeCache.txt
fi
ln -sfnT "$stack" "$project/visual_simulation/local/stack"
