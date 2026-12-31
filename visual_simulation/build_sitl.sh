#!/usr/bin/env bash
# Build flight, calibration and bridge packages in a fresh local prefix.
# With no Git checkout, snapshot the deployment's sources instead of copying an overlay.
set -eo pipefail
cd "$(dirname "$0")/.."
project="$PWD"
if (( $# > 2 )) || [[ $# == 2 && "$2" != --tag-search ]] || [[ ${1:-} == -h || ${1:-} == --help ]]; then
    echo "Usage: $0 [revision | --source] [--tag-search]" >&2
    [[ ${1:-} == -h || ${1:-} == --help ]] && exit 0
    exit 2
fi
if [[ ${1:-} == --source || ( $# == 0 && ! -e .git ) ]]; then
    revision=source
else
    revision="$(git rev-parse --verify --end-of-options "${1:-HEAD}^{commit}")"
fi

# Peak includes the source snapshot, all concurrent compilations, logs and both installs.
guard="$project/visual_simulation/ue/StrawberrySim/Source/storage_guard.py"
python="$project/.venv/bin/python"
# The isolated worker always runs this checkout's telemetry code, even with an older flight snapshot.
"$python" -B -m visual_simulation.mavlink_io.build
token="$(< /proc/sys/kernel/random/uuid)"
"$python" "$guard" --claim "$token" --pid "$$" --write "$project/visual_simulation/local" 2000000000
trap '"$python" "$guard" --release "$token"' EXIT
mkdir -p visual_simulation/local
stack="$(mktemp -d "$project/visual_simulation/local/stack-XXXXXXXX")"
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
fi
printf 'Building %s in %s\n' "$revision" "$stack"
sources=(src config/aircraft/simulation project_configuration.py tests/build_native.sh)
if [[ $revision == source ]]; then
    # Copy the Python modules, never service caches, host configuration or media.
    tar --exclude-vcs --exclude='__pycache__' --exclude='*.so' --exclude=build --exclude=install \
        --exclude=log --exclude=logs --exclude=.venv -cf - "${sources[@]}" \
        correction_service/{correction_service/*.py,extnav_patch} line_follow/*.py \
        ground_station_core/{*.py,upstream/*.py} video_service/{*.py,camera_app/*.py} \
        scripts/diagnostics/record_downcam.py | tar -xf - -C "$stack"
else
    sources+=(correction_service ground_station_core video_service)
    if git grep -q 'uav002/correction/general_settings' "$revision" -- visual_simulation/sitl/parameters.py; then
        sources+=(config/aircraft/uav002/correction/general_settings.yaml)
    fi
    if git cat-file -e "$revision:line_follow/worker.py" 2>/dev/null; then
        sources+=(line_follow)
    fi
    if git cat-file -e "$revision:scripts/diagnostics/record_downcam.py" 2>/dev/null; then
        sources+=(scripts/diagnostics/record_downcam.py)
    fi
    git archive "$revision" "${sources[@]}" | tar -xf - -C "$stack"
fi
printf '%s\n' "$revision" > "$stack/revision"
ln -s "$project/.venv" "$stack/.venv"
cd "$stack"
env -i HOME="$HOME" PATH=/usr/local/bin:/usr/bin:/bin USER="$USER" LANG=C.UTF-8 "${extra[@]}" \
    bash tests/build_native.sh --packages "${packages[@]}"
if [[ ${2:-} == --tag-search ]]; then
    grep -qx 'TAG_SEARCH_EXPERIMENT:BOOL=ON' build/onboard_control/CMakeCache.txt
fi
# A missing API library makes CMake build an identity-only bridge, unusable here.
test -x build/test-extnav/install/extnav_bridge/lib/extnav_bridge/extnav_to_vision_pose_native || {
    echo "Missing native extnav_bridge with correction_interfaces." >&2
    exit 1
}
# Replacing a binary behind an unchanged package.xml must invalidate the selection.
sha256sum install/onboard_control/lib/onboard_control/onboard_control_node \
    build/test-extnav/install/extnav_bridge/lib/extnav_bridge/extnav_to_vision_pose_native > flight.sha256
ln -sfnT "$stack" "$project/visual_simulation/local/stack"
