#!/usr/bin/env bash
# 停止独立修正 systemd unit 并清理仅属于 correction_service 的手工残留进程。

set -Eeuo pipefail

# 只处理本工作区内与启动入口匹配的服务。
readonly SERVICE_NAME="${CORRECTION_SERVICE_SYSTEMD_UNIT:-odin-correction.service}"
readonly WORKSPACE_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)"
source "${WORKSPACE_ROOT}/scripts/lib/stack_processes.bash"

# 显示停止范围与限制。
usage() {
  cat <<'EOF'
Usage: ./scripts/onboard/stop_onboard_correction.sh

Stop this checkout's odin-correction.service and any residual manual correction
node. This does not stop Odin, extnav, MAVROS, onboard_control, or video.
Stopping correction_service does not clear an active correction in extnav.
EOF
}

case "${1:-}" in
  "") ;;
  -h | --help) usage; exit 0 ;;
  *) printf '[correction-stop] ERROR: unknown option: %s\n' "$1" >&2; usage >&2; exit 2 ;;
esac
(( $# <= 1 )) || {
  printf '[correction-stop] ERROR: unexpected extra arguments\n' >&2
  exit 2
}

# 系统服务停止操作需要权限。
run_privileged() {
  if (( EUID == 0 )); then
    "$@"
  else
    sudo "$@"
  fi
}

# 未安装服务时仍可清理手动启动的节点。
unit_exists() {
  command -v systemctl >/dev/null 2>&1 &&
    systemctl cat "${SERVICE_NAME}" >/dev/null 2>&1
}

if unit_exists; then
  stack_check_unit "${SERVICE_NAME}" "${WORKSPACE_ROOT}" start_onboard_correction.sh "${WORKSPACE_ROOT}/correction_service"
  printf '[correction-stop] stopping %s...\n' "${SERVICE_NAME}"
  run_privileged systemctl stop "${SERVICE_NAME}"
else
  printf '[correction-stop] %s is not installed; cleaning manual processes only\n' \
    "${SERVICE_NAME}"
fi

# 共享下视采集可能仍在服务其他读者，不随本节点清理。
stack_stop_processes correction "${WORKSPACE_ROOT}"
if unit_exists && systemctl is-active --quiet "${SERVICE_NAME}"; then
  printf '[correction-stop] ERROR: %s is still active\n' "${SERVICE_NAME}" >&2
  exit 1
fi

printf '[correction-stop] complete: service inactive and no tracked local correction process remains\n'
printf '[correction-stop] note: any active extnav correction is unchanged\n'
