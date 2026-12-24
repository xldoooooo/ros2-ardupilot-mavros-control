#!/usr/bin/env bash
# Install only the independent downward camera recorder on a shared-camera aircraft.
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.."
if (( EUID == 0 )) || [[ $# -gt 1 || ( $# -eq 1 && "$1" != --install-only ) ]]; then
    echo 'Run as the aircraft user: video_service/deploy/install_downcam.sh [--install-only]' >&2
    exit 2
fi
unit=downcam-recorder.service
video_service/deploy/start_downcam.sh --check
stage="$(mktemp)"
trap 'rm -f -- "$stage"' EXIT
sed -e "s|ONBOARD_USER|$(id -un)|g" -e "s|ONBOARD_WORKSPACE_PATH|$PWD|g" \
    -e "s|ONBOARD_HOME_PATH|$HOME|g" "system/systemd/$unit" > "$stage"
sudo install -m 0644 "$stage" "/etc/systemd/system/$unit"
sudo systemd-analyze verify "/etc/systemd/system/$unit"
sudo systemctl daemon-reload
if [[ "${1:-}" != --install-only ]]; then
    sudo systemctl enable "$unit"
    sudo systemctl restart "$unit"
fi
