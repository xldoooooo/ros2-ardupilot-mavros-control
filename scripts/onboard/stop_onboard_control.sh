#!/usr/bin/env bash
# Operator entry to stop the onboard service and manually started flight-stack processes.

set -Eeuo pipefail

readonly service_name="ros2-ardupilot-onboard.service"
# Resolve this checkout independently of any old host environment.
readonly WORKSPACE_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)"
source "${WORKSPACE_ROOT}/scripts/lib/stack_processes.bash"

# The navigation worker already stopped the unit before cleaning up residuals.
skip_service=0
case "${1:-}" in
  '') ;;
  --skip-service) skip_service=1 ;;
  *) echo 'Usage: stop_onboard_control.sh [--skip-service]' >&2; exit 2 ;;
esac
(( $# <= 1 )) || exit 2

if ((!skip_service)) && systemctl cat "${service_name}" >/dev/null 2>&1; then
  stack_check_unit "${service_name}" "${WORKSPACE_ROOT}" start_onboard_control.sh
  sudo systemctl stop "${service_name}"
fi
stack_stop_processes flight "${WORKSPACE_ROOT}"

if systemctl is-active --quiet "${service_name}"; then
  echo "[stop] ERROR: ${service_name} is still active" >&2
  exit 1
fi
echo "[stop] complete: no tracked flight-stack process remains in ${WORKSPACE_ROOT}"
