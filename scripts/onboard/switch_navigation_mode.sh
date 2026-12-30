#!/usr/bin/env bash
# Restart the previously running flight/avoidance stacks after a verified ground-only mode switch.
set -Eeuo pipefail

# Keep the worker outside the flight unit so stopping that unit cannot kill the restart.
readonly script_path="$(realpath -- "${BASH_SOURCE[0]}")"
readonly project_root="${ONBOARD_WORKSPACE:-$(cd "$(dirname "${script_path}")/../.." && pwd)}"
readonly flight_service="ros2-ardupilot-onboard.service"
worker=0
if [[ "${1:-}" == --worker ]]; then worker=1; shift; fi
[[ $# == 1 && ( "$1" == odom || "$1" == map ) ]] || {
  echo 'Usage: switch_navigation_mode.sh odom|map' >&2; exit 2;
}
readonly requested_mode="$1"
readonly result_file="${NAVIGATION_SWITCH_RESULT_FILE:-/tmp/ros2_ardupilot_navigation_switch.result}"
switch_step="starting the restart worker"
switch_error=""

# Let the old control node clear its pending flag on launch or validation errors.
navigation_switch_exit() {
  local result=$?
  local marker
  if ((result)); then
    set +e
    local reason="Navigation switch failed at ${switch_step} (exit ${result}): ${switch_error:-inspect ${log_file:-the onboard service journal}}"
    reason="${reason//$'\n'/ }"
    echo "[navigation-switch] ${reason}" >&2
    marker="$(mktemp "${result_file}.XXXXXX")" || return 0
    printf '%s\n' "${reason}" > "${marker}"
    mv -f -- "${marker}" "${result_file}"
  fi
}
trap navigation_switch_exit EXIT

# Report failures to the control node without opening an authentication prompt.
manage_stack() {
  local output
  if ! output="$(systemctl --no-ask-password "$1" "$2" 2>&1)"; then
    switch_error="systemctl $1 $2: ${output}"
    exit 1
  fi
}

source "${project_root}/scripts/lib/stack_processes.bash"
if ((!worker)); then
  readonly worker_unit="ros2-ardupilot-navigation-switch@${requested_mode}.service"
  if grep -Fq "/${flight_service}" /proc/self/cgroup; then
    stack_check_unit "${worker_unit}" "${project_root}" switch_navigation_mode.sh
    # The caller is about to be stopped. Wait only for the worker to exec.
    if ! dispatch_output="$(systemctl --no-ask-password start "${worker_unit}" 2>&1)"; then
      switch_error="${dispatch_output} (check install_onboard_service.sh --install-restart-worker)"
      exit 1
    fi
    exit 0
  elif systemctl is-active --quiet "${flight_service}" "${AVOIDANCE_SYSTEMD_SERVICE:-ros2-ardupilot-avoidance.service}"; then
    stack_check_unit "${worker_unit}" "${project_root}" switch_navigation_mode.sh
    # A terminal caller can wait for the full transaction and see its exit status.
    exec systemctl --no-ask-password --wait start "${worker_unit}"
  fi
fi

# One transaction owns the restart; its log survives either service going down.
readonly log_root="${ONBOARD_LOG_ROOT:-/tmp/ros2_ardupilot_onboard}"
mkdir -p "${log_root}/navigation-switch"
readonly log_file="${log_root}/navigation-switch/$(date +%Y%m%d-%H%M%S)-$$.log"
exec > >(tee -a "${log_file}") 2>&1
exec 9>"${log_root}/navigation-switch/transaction.lock"
flock -n 9 || { echo '[navigation-switch] another switch is in progress'; exit 1; }
# Terminal requests do not pass through the control node's stale marker cleanup.
rm -f -- "${result_file}"
echo "[navigation-switch] requested=${requested_mode}, log=${log_file}"

source "${project_root}/scripts/lib/runtime_common.bash"
source "${project_root}/scripts/lib/odin_runtime.bash"
switch_step="loading the aircraft environment"
source "${project_root}/scripts/lib/project_config.bash"
project_config_load "${project_root}"
readonly avoidance_service="${AVOIDANCE_SYSTEMD_SERVICE:-ros2-ardupilot-avoidance.service}"
readonly navigation_env="${NAVIGATION_ENV_FILE}"
readonly project_python="${ONBOARD_PYTHON:-${project_root}/.venv/bin/python}"
[[ -x "${project_python}" ]] || { echo "Missing project Python: ${project_python}"; exit 1; }
runtime_source_setup "$(runtime_detect_ros_setup "${ONBOARD_ROS_DISTRO:-}")"
runtime_source_setup "${project_root}/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
if [[ "${ROS_DISTRO:-}" == humble ]]; then
  export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
else
  unset ROS_LOCALHOST_ONLY
  export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"
fi

selection=odom
[[ "${requested_mode}" == map ]] && selection=reloc
switch_step="validating the navigation configuration"
# The restarted stack sources this file. Detect failures before stopping anything.
if ! load_error="$(odin_load_navigation_env "${navigation_env}" 2>&1)"; then
  switch_error="${load_error}"
  exit 1
fi
selected_config="$(odin_resolve_config "${project_root}" "${selection}")"
if validation_output="$(odin_validate_map_config "${project_root}" "${selected_config}" 2>&1)"; then
  [[ -z "${validation_output}" ]] || echo "${validation_output}"
else
  switch_error="${validation_output}"
  exit 1
fi

# Read newly received ROS evidence, never a cached CLI or GUI state.
switch_step="validating fresh ground and idle status"
readonly check_script="${project_root}/scripts/lib/navigation_evidence.py"
readonly previous_driver="${log_file%.log}-driver.json"
if ground_output="$("${project_python}" "${check_script}" "${previous_driver}" --before "${requested_mode}" 2>&1)"; then
  echo "${ground_output}"
else
  switch_error="${ground_output}"
  exit 1
fi

switch_step="snapshotting the running components"
flight_was_service=0
flight_was_running=0
avoidance_was_service=0
avoidance_was_running=0
manual_avoidance_pid=""
if systemctl is-active --quiet "${flight_service}"; then
  stack_check_unit "${flight_service}" "${project_root}" start_onboard_control.sh
  flight_was_service=1
fi
if ((flight_was_service)) || [[ -n "$(stack_roots flight "${project_root}" control)" ]]; then
  flight_was_running=1
fi
((flight_was_running)) || { echo '[navigation-switch] no local flight stack is running; switch refused'; exit 1; }
if systemctl is-active --quiet "${avoidance_service}"; then
  stack_check_unit "${avoidance_service}" "${project_root}" start_avoidance.sh
  avoidance_was_service=1
fi
if ((avoidance_was_service)) || [[ -n "$(stack_roots avoidance "${project_root}")" ]]; then
  avoidance_was_running=1
fi
echo "[navigation-switch] snapshot: flight_systemd=${flight_was_service}, avoidance=${avoidance_was_running}, avoidance_systemd=${avoidance_was_service}"

switch_step="stopping the previous flight and avoidance stacks"
if ((avoidance_was_service)); then
  manage_stack stop "${avoidance_service}"
elif ((avoidance_was_running)); then
  stack_stop_processes avoidance "${project_root}"
fi
if ((flight_was_service)); then manage_stack stop "${flight_service}"; fi
bash "${project_root}/scripts/onboard/stop_onboard_control.sh" --skip-service

# Preserve unrelated per-aircraft assignments and replace only NAVIGATION_MODE.
switch_step="saving the navigation selection"
stage="$(mktemp)"
if [[ -e "${navigation_env}" ]]; then
  # awk also terminates an unrelated final assignment that lacks its newline.
  awk '!/^[[:space:]]*(export[[:space:]]+)?NAVIGATION_MODE[[:space:]]*=/' "${navigation_env}" > "${stage}"
fi
printf 'NAVIGATION_MODE=%s\n' "${requested_mode}" >> "${stage}"
# Same-mode restarts should leave the aircraft file and directory permissions intact.
if ! cmp -s "${stage}" "${navigation_env}"; then
  install -m 0644 "${stage}" "${navigation_env}"
fi
rm -f -- "${stage}"

switch_step="restarting the previously running components"
if ((flight_was_service)); then
  manage_stack start "${flight_service}"
else
  setsid bash "${project_root}/scripts/onboard/start_onboard_control.sh" \
    > "${log_file%.log}-flight.log" 2>&1 < /dev/null 9>&- &
  echo "[navigation-switch] manual flight launcher pid=$!"
fi
if ((avoidance_was_running)); then
  if ((avoidance_was_service)); then
    manage_stack start "${avoidance_service}"
  else
    setsid bash "${project_root}/scripts/onboard/start_avoidance.sh" \
      > "${log_file%.log}-avoidance.log" 2>&1 < /dev/null 9>&- &
    manual_avoidance_pid=$!
    echo "[navigation-switch] manual avoidance launcher pid=${manual_avoidance_pid}"
  fi
fi

# A saved preference is not success: wait for evidence from the restarted driver.
switch_step="waiting for the restarted Odin driver"
if ! driver_output="$("${project_python}" "${check_script}" "${previous_driver}" "${requested_mode}" 2>&1)"; then
  switch_error="${driver_output}"
  exit 1
fi
echo "${driver_output}"
switch_step="verifying the restored avoidance launcher"
if [[ -n "${manual_avoidance_pid}" ]] && ! kill -0 "${manual_avoidance_pid}" 2>/dev/null; then
  switch_error="Avoidance exited during restart; inspect ${log_file%.log}-avoidance.log"
  exit 1
fi
if ((avoidance_was_service)) && ! systemctl is-active --quiet "${avoidance_service}"; then
  switch_error="The previous avoidance service did not remain active: ${avoidance_service}"
  exit 1
fi
