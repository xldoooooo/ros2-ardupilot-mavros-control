#!/usr/bin/env bash
# Start the complete Humble/Jazzy ground station from this checkout.

set -Eeuo pipefail

readonly project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
readonly runtime_helpers="${project_root}/scripts/lib/runtime_common.bash"
readonly workspace_setup="${project_root}/install/setup.bash"
[[ -r "${runtime_helpers}" ]] || {
  echo "[ground-startup] runtime discovery helper is missing: ${runtime_helpers}" >&2
  exit 1
}
# shellcheck disable=SC1090
source "${runtime_helpers}"
# Host dependency paths are local project settings, independent of aircraft profiles.
runtime_source_environment_file "${project_root}/config/host.local.env"

ros_setup="$(runtime_detect_ros_setup "${GROUND_STATION_ROS_DISTRO:-}")" || exit 1
readonly ros_setup
preferred_python="$(
  runtime_detect_python "${project_root}" "${GROUND_STATION_PYTHON:-}"
)" || exit 1
readonly preferred_python

for required_file in "${ros_setup}" "${workspace_setup}"; do
  if [[ ! -r "${required_file}" ]]; then
    echo "[ground-startup] required setup file is missing: ${required_file}" >&2
    exit 1
  fi
done

runtime_source_setup "${ros_setup}"
runtime_source_setup "${workspace_setup}"

# 主机配置明确选择实机 domain；GUI 仿真仍独立使用 231/LOCALHOST。
hardware_domain="${GROUND_STATION_HARDWARE_DOMAIN_ID:-0}"
if [[ ! "${hardware_domain}" =~ ^[0-9]+$ ]] ||
   (( 10#${hardware_domain} > 232 || 10#${hardware_domain} == 231 )); then
  echo "[ground-startup] invalid GROUND_STATION_HARDWARE_DOMAIN_ID: ${hardware_domain}" >&2
  exit 1
fi
export ROS_DOMAIN_ID="$((10#${hardware_domain}))"
if [[ "${ROS_DISTRO:-}" == "humble" ]]; then
  export ROS_LOCALHOST_ONLY="0"
  unset ROS_AUTOMATIC_DISCOVERY_RANGE ROS_STATIC_PEERS
else
  unset ROS_LOCALHOST_ONLY
  export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"
fi

echo "[ground-startup] ROS=${ROS_DISTRO:-unknown}, Python=${preferred_python}"
echo "[ground-startup] starting ground station on ROS domain ${ROS_DOMAIN_ID}"

# 仅通知本次 GUI 一次。由所属会话完成落地、回执结算和归档，不扫描其他进程。
wait_for_ground_station_shutdown() {
  local status="$1"
  trap '' HUP INT QUIT TERM
  if [[ -n "${gui_pid:-}" ]]; then
    kill -TERM "${gui_pid}" 2>/dev/null || true
    wait "${gui_pid}" 2>/dev/null || true
  fi
  exit "${status}"
}

trap 'wait_for_ground_station_shutdown 129' HUP
trap 'wait_for_ground_station_shutdown 130' INT
trap 'wait_for_ground_station_shutdown 131' QUIT
trap 'wait_for_ground_station_shutdown 143' TERM

gui_pid=""
"${preferred_python}" "${project_root}/ground_station.py" "$@" &
gui_pid=$!
wait "${gui_pid}"
