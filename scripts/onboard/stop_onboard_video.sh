#!/usr/bin/env bash
# Stop only the local onboard video launcher's unit and owned media processes.

set -Eeuo pipefail

readonly WORKSPACE_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)"
readonly SERVICE_NAME="${VIDEO_SERVICE_SYSTEMD_UNIT:-video-service.service}"
source "${WORKSPACE_ROOT}/scripts/lib/stack_processes.bash"

restart_requested=false

# Print the stop and restart options.
usage() {
  cat <<'EOF'
Usage: ./scripts/onboard/stop_onboard_video.sh [--restart]

Without options, stop this checkout's video-service.service and its residual
video processes. Unrelated camera users and port owners are left untouched.

  --restart  Perform the same complete cleanup, then start video-service.service.
  -h, --help Show this help without changing the host.

This script never stops or restarts ros2-ardupilot-onboard.service.
EOF
}

while (($# > 0)); do
  case "$1" in
    --restart)
      restart_requested=true
      ;;
    -h | --help)
      usage
      exit 0
      ;;
    *)
      printf '[video-stop] ERROR: unknown option: %s\n' "$1" >&2
      usage >&2
      exit 2
      ;;
  esac
  shift
done

# Run the cleanup command with system permissions.
run_privileged() {
  if ((EUID == 0)); then
    "$@"
  else
    sudo "$@"
  fi
}

# Check whether the independent video unit is installed.
unit_exists() {
  command -v systemctl >/dev/null 2>&1 &&
    systemctl cat "${SERVICE_NAME}" >/dev/null 2>&1
}

if unit_exists; then
  stack_check_unit "${SERVICE_NAME}" "${WORKSPACE_ROOT}" start_onboard_video.sh
  printf '[video-stop] stopping %s...\n' "${SERVICE_NAME}"
  run_privileged systemctl stop "${SERVICE_NAME}"
fi

stack_stop_processes video "${WORKSPACE_ROOT}"
if unit_exists && systemctl is-active --quiet "${SERVICE_NAME}"; then
  printf '[video-stop] ERROR: %s is still active\n' "${SERVICE_NAME}" >&2
  exit 1
fi

printf '[video-stop] complete: no tracked onboard video process remains in %s\n' "${WORKSPACE_ROOT}"
if "${restart_requested}"; then
  unit_exists || {
    printf '[video-stop] ERROR: cannot restart missing unit %s\n' \
      "${SERVICE_NAME}" >&2
    exit 1
  }
  stack_check_unit "${SERVICE_NAME}" "${WORKSPACE_ROOT}" start_onboard_video.sh
  printf '[video-stop] starting %s...\n' "${SERVICE_NAME}"
  run_privileged systemctl start "${SERVICE_NAME}"
  if ! systemctl is-active --quiet "${SERVICE_NAME}"; then
    printf '[video-stop] ERROR: %s did not become active\n' "${SERVICE_NAME}" >&2
    exit 1
  fi
  printf '[video-stop] restart complete: %s is active\n' "${SERVICE_NAME}"
fi
