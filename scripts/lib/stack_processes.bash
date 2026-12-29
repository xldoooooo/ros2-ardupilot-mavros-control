#!/usr/bin/env bash
# Verify service and process ownership before stopping a manually launched stack.

# A service name is shared across checkouts. Never stop another working directory.
stack_check_unit() {
  local unit="$1" workspace="$2" launcher="$3" directory command expected_directory="${4:-$2}"
  local environment mode entry="scripts/onboard/$3"
  directory="$(systemctl show --property=WorkingDirectory --value "${unit}")" || directory=""
  command="$(systemctl show --property=ExecStart --value "${unit}")" || command=""
  # systemctl show reports the complete argv, which may contain a launcher as data.
  command="${command#*argv\[\]=}"
  command="${command%% ;*}"
  if [[ -n "${directory}" && "${directory}" -ef "${expected_directory}" ]]; then
    if [[ "${launcher}" == switch_navigation_mode.sh ]]; then
      mode="${unit##*@}"
      [[ "${command}" == "/bin/bash ${entry} --worker ${mode%.service}" ]] && return 0
    elif [[ "${command}" == "${workspace}/${entry}" ||
            "${command}" == "/bin/bash -lc exec \"${workspace}/${entry}\"" ]]; then
      return 0
    elif [[ "${command}" == '/bin/bash -lc exec "${ONBOARD_WORKSPACE}/'"${entry}\"" ]]; then
      environment="$(systemctl show --property=Environment --value "${unit}")" || environment=""
      [[ " ${environment} " == *" ONBOARD_WORKSPACE=${workspace} "* ]] && return 0
    fi
  fi
  echo "[stop] Cannot verify ${unit} in ${workspace} (WorkingDirectory=${directory}); left untouched" >&2
  return 1
}

# Read the process birth tick, excluding exited children still awaiting wait().
stack_birth() {
  local stat
  local -a fields
  IFS= read -r stat 2>/dev/null < "/proc/$1/stat" || return 1
  read -r -a fields <<< "${stat##*) }"
  [[ "${fields[0]}" != Z && "${fields[0]}" != X && -n "${fields[19]:-}" ]] || return 1
  printf '%s\n' "${fields[19]}"
}

# Check contradictory ownership evidence for both candidate roots and their descendants.
stack_read_context() {
  local pid="$1" role="$2" root="$3" entry arg path owner
  local -n argv="$4" workdir="$5" tag="$6"
  local -a environment
  mapfile -d '' -t argv 2>/dev/null < "/proc/${pid}/cmdline" || return 1
  ((${#argv[@]})) || return 1
  workdir=""
  tag=""
  mapfile -d '' -t environment 2>/dev/null < "/proc/${pid}/environ" || return 1
  for entry in "${environment[@]}"; do
    case "${entry}" in
      ONBOARD_WORKSPACE=*) workdir="${entry#*=}" ;;
      ROS2_ARDUPILOT_STACK=*) tag="${entry#*=}" ;;
    esac
  done
  [[ -z "${tag}" || "${tag}" == "${role}:${root}" ]] || return 1
  [[ -z "${workdir}" || "${workdir}" == "${root}" || "${workdir}" -ef "${root}" ]] || return 1
  for arg in "${argv[@]}"; do
    [[ "${arg}" != correction_service.shared_camera ]] || return 1
    # Aircraft files can contradict stale inherited variables. Ordinary overlay paths are valid.
    path="${arg#*:=}"
    path="${path#--params-file=}"
    case "${path}" in
      config/aircraft/*) owner="/proc/${pid}/cwd" ;;
      */config/aircraft/*)
        owner="${path%/config/aircraft/*}"
        if [[ "${path}" != /* ]]; then owner="/proc/${pid}/cwd/${owner}"; fi ;;
      *) continue ;;
    esac
    [[ "${owner:-/}" -ef "${root}" ]] || return 1
  done
  return 0
}

# Check only the invoked program or interpreter's script, never a later argument.
stack_owns_process() {
  local pid="$1" role="$2" root="$3" scope="${4:-all}" workspace marker program
  local -a args
  stack_read_context "${pid}" "${role}" "${root}" args workspace marker || return 1
  case "${args[0]##*/}" in
    bash|sh|python|python3|python3.*) args=("${args[@]:1}") ;;
  esac
  program="${args[0]:-}"
  [[ -n "${program}" ]] || return 1
  if [[ "${program}" != /* && "${program}" == */* ]]; then
    program="$(realpath -m "/proc/${pid}/cwd/${program}")" || return 1
  fi
  # A standalone bridge or driver cannot establish that the local control stack is running.
  if [[ "${scope}" == control ]]; then
    case "${program##*/}" in
      start_onboard_control.sh|onboard_control_node) ;;
      ros2) [[ "${args[2]:-}" == onboard_control ]] || return 1 ;;
      *) return 1 ;;
    esac
  fi
  case "${role}:${program}" in
    avoidance:"${root}"/scripts/onboard/start_avoidance.sh) return 0 ;;
    correction:"${root}"/scripts/onboard/start_onboard_correction.sh|\
    correction:"${root}"/install/correction_service/lib/correction_service/correction_node) return 0 ;;
    video:"${root}"/scripts/onboard/start_onboard_video.sh|video:"${root}"/video_service/onboard_video_node.py) return 0 ;;
    flight:"${root}"/scripts/onboard/start_onboard_control.sh|flight:"${root}"/scripts/onboard/components/start_*.sh) return 0 ;;
    flight:"${root}"/install/onboard_control/lib/onboard_control/onboard_control_node) return 0 ;;
  esac
  # Track detached media writers only by launcher identity, never device or port ownership.
  if [[ "${role}" == video ]]; then
    case "${program##*/}" in
      ffmpeg|mediamtx) [[ "${marker}" == "video:${root}" ]] ;;
      -m) [[ "${args[1]:-}" == video_service.onboard_video_node && "${workspace}" == "${root}" ]] ;;
      *) return 1 ;;
    esac
    return
  fi
  [[ "${workspace}" -ef "${root}" ]] || return 1
  if [[ "${role}" == correction ]]; then
    [[ "${program##*/}" == ros2 && "${args[1]:-}" == run &&
       "${args[2]:-}" == correction_service && "${args[3]:-}" == correction_node ]]
    return
  fi
  # The manual launcher execs ros2 with this aircraft's absolute configuration.
  if [[ "${role}" == avoidance ]]; then
    [[ "${program##*/}" == ros2 && "${args[1]:-}" == launch && "${args[2]:-}" == avoidance_bridge &&
       "${args[3]:-}" == avoidance.launch.py && -n "${AVOIDANCE_CONFIG_FILE:-}" &&
       "${args[4]:-}" == "config:=${AVOIDANCE_CONFIG_FILE}" ]]
    return
  fi
  case "${program##*/}" in
    onboard_control_node)
      [[ "${program}" != */* || "${program}" == "${root}"/build/onboard_control/* ]] && return 0 ;;
    host_sdk_sample|image_overlay_node)
      # Local packages can be installed twice. Conflicting executable paths take precedence.
      [[ "${program}" != */* || "${program}" == "${root}"/drivers/odin/* ]] && return 0 ;;
    mavros_node|extnav_to_vision_pose) return 0 ;;
    ros2)
      case "${args[1]:-}:${args[2]:-}:${args[3]:-}" in
        launch:"${root}"/config/mavros/aircraft.launch.xml:*|launch:odin_ros_driver:odin1_ros2.launch.py|\
        launch:onboard_control:control.launch.py|run:extnav_bridge:extnav_to_vision_pose) return 0 ;;
      esac ;;
  esac
  return 1
}

# Snapshot only verified launchers and nodes. pgrep output is never a signal target by itself.
stack_roots() {
  local role="$1" root="$2" scope="${3:-all}" pid pattern birth
  if [[ "${role}" == video ]]; then
    pattern='start_onboard_video\.sh|onboard_video_node|ffmpeg|mediamtx'
  elif [[ "${role}" == avoidance ]]; then
    pattern='start_avoidance\.sh|ros2 launch avoidance_bridge'
  elif [[ "${role}" == correction ]]; then
    pattern='start_onboard_correction\.sh|correction_node'
  else
    pattern='start_onboard_control\.sh|start_(link|mavros|odin|extnav)\.sh|ros2 (run|launch)|mavros_node|host_sdk_sample|image_overlay_node|extnav_to_vision_pose|onboard_control_node'
  fi
  while read -r pid; do
    [[ "${pid}" =~ ^[0-9]+$ ]] && ((pid > 1 && pid != $$ && pid != PPID)) || continue
    birth="$(stack_birth "${pid}")" || continue
    if stack_owns_process "${pid}" "${role}" "${root}" "${scope}"; then
      printf '%s %s\n' "${pid}" "${birth}"
    else
      echo "[stop] PID ${pid} does not have verified ${role} ownership; skipped" >&2
    fi
  done < <(pgrep -f -- "${pattern}" || true)
}

# Keep detached children after their parent exits, but leave a shared downcam source alone.
stack_stop_processes() {
  local role="$1" root="$2" pid parent birth tree signal attempts attempt changed=1
  local workspace marker
  local -a args
  local -A targets=() parents=() callers=()
  while read -r pid birth; do
    targets["${pid}"]="${birth}"
  done < <(stack_roots "${role}" "${root}")
  ((${#targets[@]})) || return 0
  tree="$(ps -eo pid=,ppid=)"
  # A manual restart worker can still descend from the controller it must stop.
  # Cut that branch at the first verified target, including the setsid waiter and tee.
  while read -r pid parent; do
    [[ -n "${pid}" ]] && parents["${pid}"]="${parent}"
  done <<< "${tree}"
  pid=$$
  while ((pid > 1)) && [[ -z "${targets[${pid}]:-}" && -z "${callers[${pid}]:-}" ]]; do
    callers["${pid}"]=1
    pid="${parents[${pid}]:-0}"
  done
  while ((changed)); do
    changed=0
    while read -r pid parent; do
      [[ -n "${parent}" && -n "${pid}" ]] || continue
      [[ -z "${callers[${pid}]:-}" ]] || continue
      [[ -n "${targets[${parent}]:-}" && -z "${targets[${pid}]:-}" ]] || continue
      [[ "$(stack_birth "${parent}")" == "${targets[${parent}]}" ]] || continue
      birth="$(stack_birth "${pid}")" || continue
      stack_read_context "${pid}" "${role}" "${root}" args workspace marker || continue
      targets["${pid}"]="${birth}"
      changed=1
    done <<< "${tree}"
  done

  # Revalidate every captured PID before escalation. Never adopt a replacement process.
  for signal in INT TERM KILL; do
    for pid in "${!targets[@]}"; do
      [[ "$(stack_birth "${pid}")" == "${targets[${pid}]}" ]] || continue
      printf '[stop] %s: SIG%s PID %s\n' "${role}" "${signal}" "${pid}"
      kill "-${signal}" "${pid}" 2>/dev/null || true
    done
    attempts=50
    [[ "${signal}" == KILL ]] && attempts=20
    for ((attempt = 0; attempt < attempts; attempt++)); do
      for pid in "${!targets[@]}"; do
        [[ "$(stack_birth "${pid}")" == "${targets[${pid}]}" ]] || unset 'targets[$pid]'
      done
      ((${#targets[@]})) || return 0
      sleep 0.1
    done
  done
  echo "[stop] ${role} processes still running: ${!targets[*]}" >&2
  return 1
}
