#!/usr/bin/env bash
# Auto-discover, launch, and supervise the four onboard ROS components.

set -Eeuo pipefail

readonly project_root="${ONBOARD_WORKSPACE:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}"
readonly runtime_helpers="${project_root}/scripts/lib/runtime_common.bash"
readonly onboard_setup="${project_root}/install/setup.bash"
# Repository-owned profile selects only the plugins used by the aircraft stack.
readonly mavros_launch="${project_root}/config/mavros/aircraft.launch.xml"
[[ -r "${runtime_helpers}" ]] || {
  echo "[startup] runtime discovery helper is missing: ${runtime_helpers}" >&2
  exit 1
}
# shellcheck disable=SC1090
source "${runtime_helpers}"
# shellcheck disable=SC1090
source "${project_root}/scripts/lib/odin_runtime.bash"

odin_parse_options "$@" || exit $?
if ((odin_help)); then
  echo "Usage: bash scripts/onboard/start_onboard_control.sh [-c odom|slam|reloc|original|/path/config.yaml] [--check]"
  echo "Default: navigation.env mode (odom when absent). --check validates without starting components."
  exit 0
fi

source "${project_root}/scripts/lib/project_config.bash"
project_config_load "${project_root}"
odin_default_selection

ros_setup="$(runtime_detect_ros_setup "${ONBOARD_ROS_DISTRO:-}")" || exit 1
readonly ros_setup
fcu_device="$(runtime_detect_fcu_device "${MAVROS_FCU_DEVICE:-}")" || exit 1
readonly fcu_device
readonly fcu_baud="${MAVROS_FCU_BAUD:-460800}"
readonly log_root="${ONBOARD_LOG_ROOT:-/tmp/ros2_ardupilot_onboard}"

# All four participants inherit one domain. Domain 0 matches the current manual setup.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
if [[ "${ros_setup}" == */humble/setup.bash ]]; then
  export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
  unset ROS_AUTOMATIC_DISCOVERY_RANGE ROS_STATIC_PEERS
else
  unset ROS_LOCALHOST_ONLY
  export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"
fi

for required_path in \
  "${ros_setup}" \
  "${onboard_setup}" \
  "${mavros_launch}" \
  "${project_root}/config/mavros/aircraft_plugins.yaml" \
  "${fcu_device}"
do
  if [[ ! -e "${required_path}" ]]; then
    echo "[startup] required path is missing: ${required_path}" >&2
    exit 1
  fi
done

runtime_source_setup "${ros_setup}"

for required_command in ros2 setsid stdbuf sed tee timeout grep pgrep; do
  if ! command -v "${required_command}" >/dev/null 2>&1; then
    echo "[startup] required command is missing: ${required_command}" >&2
    exit 1
  fi
done

runtime_source_setup "${onboard_setup}"

# A configured fix supplies MAVROS itself and need not be in the automatic search roots.
if [[ -z "${MAVROS_OVERLAY_SETUP:-}" ]]; then
  runtime_ensure_package mavros
fi
runtime_ensure_package extnav_bridge "${EXTNAV_OVERLAY_SETUP:-}"

# Apply the explicitly selected MAVROS fix after generic package discovery.
if [[ -n "${MAVROS_OVERLAY_SETUP:-}" ]]; then
  runtime_ensure_package mavros "${MAVROS_OVERLAY_SETUP}"
fi
# Source Odin last so pre-existing external workspaces cannot select the old driver.
odin_source_project_overlay "${project_root}"

# A later overlay can shadow even a matching local package version.
for onboard_package in guided_interfaces onboard_control; do
  runtime_verify_workspace_package_install "${project_root}" "${onboard_package}" --active || exit 1
done
if [[ -n "${EXTNAV_OVERLAY_SETUP:-}" ]]; then
  extnav_root="$(runtime_package_overlay_root extnav_bridge "${EXTNAV_OVERLAY_SETUP}")"
  runtime_checked_package_prefix extnav_bridge "${extnav_root}" >/dev/null
fi
if [[ -n "${MAVROS_OVERLAY_SETUP:-}" ]]; then
  mavros_root="$(runtime_package_overlay_root mavros "${MAVROS_OVERLAY_SETUP}")"
  runtime_checked_package_prefix mavros "${mavros_root}" >/dev/null
fi
odin_config_file="$(odin_resolve_config "${project_root}" "${odin_config_selection}")" || exit $?
readonly odin_config_file
odin_validate_map_config "${project_root}" "${odin_config_file}"

# Duplicate MAVROS or control nodes can contend for the serial port or setpoint topic.
readonly process_pattern='mavros_node|odin1_ros2.launch.py|odin.launch.py|extnav_to_vision_pose|onboard_control_node'
existing_processes="$(pgrep -af "${process_pattern}" || true)"
if [[ -n "${existing_processes}" ]]; then
  echo "[startup] refusing to create duplicate flight-stack processes:" >&2
  echo "${existing_processes}" >&2
  exit 1
fi

echo "[startup] auto-discovered ROS=${ROS_DISTRO:-unknown}"
echo "[startup] workspace=${project_root}"
echo "[startup] FCU=${fcu_device}:${fcu_baud}"
echo "[startup] mavros=$(runtime_package_prefix mavros)"
echo "[startup] mavros profile=${mavros_launch}"
echo "[startup] odin=$(runtime_package_prefix odin_ros_driver)"
echo "[startup] odin config=${odin_config_file}"
echo "[startup] mavros config=${MAVROS_CONFIG_FILE}"
echo "[startup] extnav config=${ODIN_EXTRINSICS_FILE}"
echo "[startup] control config=${ONBOARD_CONTROL_CONFIG}"
echo "[startup] extnav=$(runtime_package_prefix extnav_bridge)"

if ((odin_check)); then
  echo "[startup] discovery check passed; no component was started"
  exit 0
fi

runtime_wait_for_lan_ipv4

readonly run_stamp="$(date '+%Y%m%d-%H%M%S')"
readonly run_directory="${log_root}/${run_stamp}"
mkdir -p "${run_directory}"

declare -a component_names=()
declare -a component_pids=()
cleanup_started=0
readiness_pid=""

# Start a component in its own session while preserving each command argument.
launch_component() {
  local name="$1"
  shift
  local log_file="${run_directory}/${name}.log"

  # A separate session lets Ctrl+C stop each ros2 launch tree, including child nodes.
  setsid "$@" \
    > >(stdbuf -oL sed -u "s/^/[${name}] /" | tee -a "${log_file}") 2>&1 &
  local pid=$!
  component_names+=("${name}")
  component_pids+=("${pid}")
  echo "[startup] ${name} started: pid=${pid}, log=${log_file}"
}

# Return whether every launched component is still running.
children_alive() {
  local pid
  for pid in "${component_pids[@]}"; do
    if ! kill -0 "${pid}" 2>/dev/null; then
      return 1
    fi
  done
  return 0
}

# Return whether cleanup still has a live component to stop.
any_child_alive() {
  local pid
  for pid in "${component_pids[@]}"; do
    if kill -0 "${pid}" 2>/dev/null; then
      return 0
    fi
  done
  return 1
}

# Stop the passive status observer, including an in-progress readiness check.
stop_observer() {
  if [[ -n "${readiness_pid}" ]]; then
    kill -TERM -- "-${readiness_pid}" 2>/dev/null || true
    wait "${readiness_pid}" 2>/dev/null || true
    readiness_pid=""
  fi
}

# A failed localization process must not take down the controller's LAND path.
# Leave the two core processes supervised until a new, local ground report or a manual stop.
preserve_land_path() {
  local index pid observer_result=0
  local -a core=() discovery=(ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  for index in "${!component_pids[@]}"; do
    case "${component_names[index]}" in
      mavros|onboard)
        pid="${component_pids[index]}"
        kill -0 "${pid}" 2>/dev/null || return 0
        core+=("${pid}") ;;
    esac
  done
  stop_observer
  echo "[startup] localization exited, retaining MAVROS and onboard until confirmed disarmed on ground" >&2
  if [[ "${ROS_DISTRO:-}" == humble ]]; then discovery=(ROS_LOCALHOST_ONLY=1); fi
  setsid env -u ROS_STATIC_PEERS -u ROS_DISCOVERY_SERVER "${discovery[@]}" \
    ros2 topic echo --no-daemon --qos-profile sensor_data --qos-durability volatile --once \
    --filter 'm.fcu_connected and m.on_ground and not m.armed and not m.controller_active' \
    /onboard_control/status guided_interfaces/msg/ControlStatus \
    > "${run_directory}/ground.log" 2>&1 &
  readiness_pid=$!
  wait -n "${core[@]}" "${readiness_pid}" || observer_result=$?
  for pid in "${core[@]}"; do kill -0 "${pid}" 2>/dev/null || return 0; done
  if ((observer_result == 0)) && grep -qx 'on_ground: true' "${run_directory}/ground.log"; then
    echo "[startup] local controller confirmed disarmed on ground"
    return 0
  fi
  echo "[startup] ground state unknown, retaining control processes until manual stop" >&2
  wait -n "${core[@]}" || true
}

# Stop only the process sessions created by this launcher.
cleanup() {
  local exit_code=$?
  local pid
  local attempt

  if ((cleanup_started)); then
    return "${exit_code}"
  fi
  cleanup_started=1
  trap - EXIT INT TERM

  stop_observer

  if ((${#component_pids[@]} > 0)); then
    echo "[startup] stopping all four components..."
  fi
  for pid in "${component_pids[@]}"; do
    if kill -0 "${pid}" 2>/dev/null; then
      kill -INT -- "-${pid}" 2>/dev/null || true
    fi
  done

  for attempt in {1..50}; do
    any_child_alive || break
    sleep 0.1
  done
  for pid in "${component_pids[@]}"; do
    if kill -0 "${pid}" 2>/dev/null; then
      kill -TERM -- "-${pid}" 2>/dev/null || true
    fi
  done
  for pid in "${component_pids[@]}"; do
    wait "${pid}" 2>/dev/null || true
  done
  echo "[startup] components stopped; logs retained at ${run_directory}"
  return "${exit_code}"
}

trap cleanup EXIT
trap 'exit 130' INT TERM

launch_component "mavros" \
  ros2 launch "${mavros_launch}" "fcu_url:=${fcu_device}:${fcu_baud}" "config_yaml:=${MAVROS_CONFIG_FILE}"
launch_component "odin" \
  ros2 launch odin_ros_driver odin1_ros2.launch.py "config_file:=${odin_config_file}"
launch_component "extnav" \
  ros2 run extnav_bridge extnav_to_vision_pose --ros-args \
  --params-file "${ODIN_EXTRINSICS_FILE}"
launch_component "onboard" \
  bash --noprofile --norc -c 'cd -- "$1"; shift; exec "$@"' onboard \
  "${project_root}" ros2 launch onboard_control control.launch.py \
  "navigation_switch_script:=${project_root}/scripts/onboard/switch_navigation_mode.sh"

echo "[startup] all components launched on ROS domain ${ROS_DOMAIN_ID}"
if ! runtime_ensure_mavros_timesync; then
  if ! children_alive; then preserve_land_path; fi
  exit 1
fi
echo "[startup] waiting for a safe, unarmed readiness snapshot (no control commands are sent)..."

# Keep one DDS subscriber alive. GNU timeout uses a relative timer, so NTP wall-clock
# steps cannot expire this wait early (unlike Bash SECONDS on this platform).
# All readiness fields must be true in the SAME newly received, unarmed snapshot.
readonly readiness_filter='not m.armed and m.fcu_connected and m.message_rates_configured and m.thrust_mode_verified and m.local_position_valid and m.navigation_ready'
setsid timeout --signal=TERM --kill-after=3 120 ros2 topic echo \
  --no-daemon \
  --spin-time 0.1 \
  --qos-profile sensor_data \
  --qos-reliability best_effort \
  --qos-durability volatile \
  --once --filter "${readiness_filter}" \
  /onboard_control/status guided_interfaces/msg/ControlStatus \
  > "${run_directory}/readiness.log" 2>&1 &
readiness_pid=$!
while kill -0 "${readiness_pid}" 2>/dev/null; do
  if ! children_alive; then
    echo "[startup] a component exited during readiness checks" >&2
    preserve_land_path
    exit 1
  fi
  sleep 0.1
done
ready=0
if wait "${readiness_pid}"; then
  ready=1
fi
readiness_pid=""

if ((ready)); then
  echo "[startup] READY: FCU connected, unarmed, rates/parameters/local position and navigation verified"
else
  echo "[startup] WARNING: processes remain running, but full readiness was not reached in time" >&2
  echo "[startup] inspect ${run_directory} and /onboard_control/status before any manual flight" >&2
fi

echo "[startup] press Ctrl+C once to stop all four components"
exited_pid=""
set +e
wait -n -p exited_pid "${component_pids[@]}"
component_exit_code=$?
set -e

exited_name="unknown"
for index in "${!component_pids[@]}"; do
  if [[ "${component_pids[${index}]}" == "${exited_pid:-}" ]]; then
    exited_name="${component_names[${index}]}"
    break
  fi
done
echo "[startup] component ${exited_name} exited unexpectedly with code ${component_exit_code}" >&2
preserve_land_path
if ((component_exit_code == 0)); then
  component_exit_code=1
fi
exit "${component_exit_code}"
