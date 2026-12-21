#!/usr/bin/env bash
# Build only the tested local flight, calibration and bridge packages in a fresh snapshot.
# A separate prefix keeps field environments and in-progress ABI changes out of the run.
set -eo pipefail
cd "$(dirname "$0")/.."
project="$PWD"
mkdir -p visual_simulation/local
stack="$(mktemp -d "$project/visual_simulation/local/stack-XXXXXXXX")"
revision="$(git rev-parse --verify "${1:-HEAD}^{commit}")"
printf 'Building %s in %s\n' "$revision" "$stack"
git archive "$revision" src correction_service config/aircraft/simulation \
    config/aircraft/uav002/correction/general_settings.yaml project_configuration.py \
    ground_station_core video_service tests/build_native.sh | tar -xf - -C "$stack"
if git cat-file -e "$revision:line_follow/worker.py" 2>/dev/null; then
    git archive "$revision" line_follow | tar -xf - -C "$stack"
fi
printf '%s\n' "$revision" > "$stack/revision"
ln -s "$project/.venv" "$stack/.venv"
cd "$stack"
env -i HOME="$HOME" PATH=/usr/local/bin:/usr/bin:/bin USER="$USER" LANG=C.UTF-8 \
    bash tests/build_native.sh --packages onboard_control correction_native extnav_bridge
ln -sfnT "$stack" "$project/visual_simulation/local/stack"
