#!/usr/bin/env bash
# Shared runtime discovery library for the ground and onboard shell launchers.

# Print an error and stop the current launcher without mutating the host.
runtime_die() {
  printf '[runtime-discovery] ERROR: %s\n' "$*" >&2
  return 1
}

# Give cold-boot LAN setup up to 30 seconds before DDS enumerates interfaces.
runtime_wait_for_lan_ipv4() {
  local timeout_seconds="${1:-30}"
  local attempt source_ip interface address unused
  if [[ "${ROS_LOCALHOST_ONLY:-0}" == 1 ||
        "${ROS_AUTOMATIC_DISCOVERY_RANGE:-}" == LOCALHOST ]]; then
    return 0
  fi
  if ! command -v ip >/dev/null 2>&1; then
    printf '[runtime-discovery] WARN: ip unavailable; starting without LAN readiness check\n' >&2
    return 0
  fi
  printf '[runtime-discovery] waiting up to %ss for LAN IPv4 before creating DDS participants\n' \
    "${timeout_seconds}"
  for ((attempt = 0; attempt <= timeout_seconds * 4; attempt++)); do
    source_ip="$(ip -4 route show default 2>/dev/null | awk '
      !/linkdown/ { for (i = 1; i < NF; i++) {
        if ($i == "src" && $(i + 1) !~ /^127\./) { print $(i + 1); exit }
      } }')"
    # A LAN without a gateway is valid; virtual bridges must not mask Wi-Fi startup.
    if [[ -z "${source_ip}" ]]; then
      while read -r unused interface unused address unused; do
        if [[ -e "/sys/class/net/${interface%%@*}/device" ]]; then
          source_ip="${address%/*}"
          break
        fi
      done < <(ip -4 -o addr show up scope global 2>/dev/null)
    fi
    if [[ -n "${source_ip}" ]]; then
      printf '[runtime-discovery] LAN IPv4 ready: %s\n' "${source_ip}"
      return 0
    fi
    ((attempt < timeout_seconds * 4)) && sleep 0.25
  done
  printf '[runtime-discovery] WARN: no LAN IPv4 after %ss; continuing offline; restart services after LAN returns to restore DDS discovery\n' \
    "${timeout_seconds}" >&2
}

# ROS-generated setup files may inspect optional unset variables.
runtime_source_setup() {
  # Bash restores the caller's options when this function returns, even on source failure.
  local -
  local setup_file="$1"
  if [[ ! -f "${setup_file}" || ! -r "${setup_file}" ]]; then
    runtime_die "setup file is not readable: ${setup_file}"
    return 1
  fi
  set +u
  # shellcheck disable=SC1090
  source "${setup_file}"
  # An enclosing conditional can disable errexit; preserve the actual status in that case.
  local load_status=$?
  if ((load_status)); then
    printf '[runtime-discovery] ERROR: failed to load %s (exit %s)\n' "${setup_file}" "${load_status}" >&2
  fi
  return "${load_status}"
}

# Load an optional per-host EnvironmentFile and export its assignments to children.
runtime_source_environment_file() {
  local -
  local environment_file="$1"
  [[ -e "${environment_file}" || -L "${environment_file}" ]] || return 0
  set -a
  runtime_source_setup "${environment_file}"
}

# All downcam readers use the same capture package and Python ABI as the local worker.
runtime_camera_pythonpath() {
  local root="$1" version native
  version="$("${root}/.venv/bin/python" -I -S -c 'import sys; print("python%d.%d" % sys.version_info[:2])')" || return
  native="${root}/install/correction_native/lib/${version}/site-packages"
  export PYTHONPATH="${root}/correction_service:${native}:${root}${PYTHONPATH:+:${PYTHONPATH}}"
}

# Read one ROS package version from its manifest without loading the overlay.
runtime_package_manifest_version() {
  local manifest="$1"
  local version
  if [[ ! -r "${manifest}" ]]; then
    runtime_die "package manifest is not readable: ${manifest}"
    return 1
  fi
  version="$(
    sed -n 's:.*<version>\([^<]*\)</version>.*:\1:p' "${manifest}" |
      head -n 1
  )"
  if [[ -z "${version}" ]]; then
    runtime_die "package manifest has no version: ${manifest}"
    return 1
  fi
  printf '%s\n' "${version}"
}

# Refuse to launch a stale install tree after source/interface updates.
runtime_verify_workspace_package_install() {
  local runtime_project_root="$1"
  local package_name="$2"
  local install_prefix="${runtime_project_root}/install/${package_name}"
  local source_manifest=
  local installed_manifest=
  local source_version=
  local installed_version=

  if [[ "${3:-}" == --active ]]; then
    # Resolve the checkout first so a foreign package symlink cannot authorize itself.
    install_prefix="$(runtime_checked_package_prefix "${package_name}" \
      "$(realpath -- "${runtime_project_root}")/install")" || return 1
  fi
  source_manifest="${runtime_project_root}/src/${package_name}/package.xml"
  installed_manifest="${install_prefix}/share/${package_name}/package.xml"
  source_version="$(runtime_package_manifest_version "${source_manifest}")" || return 1
  installed_version="$(runtime_package_manifest_version "${installed_manifest}")" || {
    runtime_die \
      "${package_name} is not installed from the current checkout; run onboard_workspace.sh verify"
    return 1
  }
  if [[ "${source_version}" != "${installed_version}" ]]; then
    runtime_die \
      "stale ${package_name} install: source=${source_version}, installed=${installed_version}; run onboard_workspace.sh verify before starting"
    return 1
  fi
  if [[ "${3:-}" == --active ]]; then
    printf '[runtime-discovery] package=%s prefix=%s package_version=%s\n' \
      "${package_name}" "${install_prefix}" "${installed_version}"
  fi
}

# Resolve Humble/Jazzy from an explicit choice, the active shell, or the host OS.
runtime_detect_ros_setup() {
  local requested_distro="${1:-}"
  local ros_root="${ROS_INSTALL_ROOT:-/opt/ros}"
  local os_version=""
  local -a candidates=()
  local -a available=()
  local candidate setup_file

  local os_release_file="${RUNTIME_OS_RELEASE_FILE:-/etc/os-release}"
  if [[ -r "${os_release_file}" ]]; then
    os_version="$(
      sed -n 's/^VERSION_ID="\{0,1\}\([^" ]*\)"\{0,1\}$/\1/p' \
        "${os_release_file}" | head -n 1
    )"
  fi

  [[ -n "${requested_distro}" ]] && candidates+=("${requested_distro}")
  case "${os_version}" in
    22.04) candidates+=(humble) ;;
    24.04) candidates+=(jazzy) ;;
  esac
  [[ -n "${ROS_DISTRO:-}" ]] && candidates+=("${ROS_DISTRO}")
  candidates+=(humble jazzy)

  for candidate in "${candidates[@]}"; do
    setup_file="${ros_root}/${candidate}/setup.bash"
    if [[ -r "${setup_file}" && ! " ${available[*]} " =~ " ${candidate} " ]]; then
      available+=("${candidate}")
    fi
  done
  ((${#available[@]} > 0)) || {
    runtime_die "no supported ROS setup found below ${ros_root} (humble or jazzy)"
    return 1
  }
  printf '%s/%s/setup.bash\n' "${ros_root}" "${available[0]}"
}

# Return the first project-local Python, falling back to the current PATH.
runtime_detect_python() {
  local runtime_project_root="$1"
  local requested_python="${2:-}"
  local candidate
  local -a candidates=()

  [[ -n "${requested_python}" ]] && candidates+=("${requested_python}")
  candidates+=(
    "${runtime_project_root}/.venv/bin/python3"
    "${runtime_project_root}/venv/bin/python3"
  )
  if command -v python3 >/dev/null 2>&1; then
    candidates+=("$(command -v python3)")
  fi

  for candidate in "${candidates[@]}"; do
    if [[ -x "${candidate}" ]]; then
      printf '%s\n' "${candidate}"
      return 0
    fi
  done
  runtime_die "no executable Python 3 found; create ${runtime_project_root}/.venv"
}

# Read the ament package index in overlay order without starting the Python ROS CLI.
# Resolve on every call: sourcing another setup may change AMENT_PREFIX_PATH.
runtime_package_prefix() {
  local package_name="$1"
  local prefix
  local -a prefixes=()
  IFS=: read -r -a prefixes <<<"${AMENT_PREFIX_PATH:-}"
  for prefix in "${prefixes[@]}"; do
    [[ -n "${prefix}" ]] || continue
    if [[ -f "${prefix}/share/ament_index/resource_index/packages/${package_name}" ]]; then
      printf '%s\n' "${prefix}"
      return 0
    fi
  done
  return 1
}

# Accept either a merged or an isolated colcon install, comparing physical paths.
runtime_checked_package_prefix() {
  local package_name="$1" install_root="$2" prefix
  prefix="$(runtime_package_prefix "${package_name}")" || {
    runtime_die "${package_name} is not visible in ${install_root}"
    return 1
  }
  prefix="$(realpath -- "${prefix}")" || return 1
  if [[ "${prefix}" != "${install_root}" && "${prefix}" != "${install_root}/${package_name}" ]]; then
    runtime_die "${package_name} is shadowed by ${prefix}; expected under ${install_root}"
    return 1
  fi
  printf '%s\n' "${prefix}"
}

# Resolve a workspace setup or a package-level share/<package>/local_setup.bash.
runtime_package_overlay_root() {
  local package_name="$1" setup_file root
  setup_file="$(realpath -- "$2")" || return 1
  root="${setup_file%/*}"
  printf '%s\n' "${root%/share/"${package_name}"}"
}

# Reload an overlay at the front even when colcon would skip existing path entries.
runtime_source_overlay_first() {
  local setup_file="$1"
  local overlay_root="$2"
  local variable entry retained
  local -a entries=()
  [[ -r "${setup_file}" ]] || { runtime_die "setup file is not readable: ${setup_file}"; return 1; }
  overlay_root="$(realpath -- "${overlay_root}")" || return 1
  for variable in AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH PATH PYTHONPATH PKG_CONFIG_PATH; do
    [[ -v "${variable}" ]] || continue
    retained=""
    IFS=: read -r -a entries <<<"${!variable}"
    for entry in "${entries[@]}"; do
      case "${entry}" in
        "${overlay_root}"|"${overlay_root}"/*) continue ;;
      esac
      retained+="${retained:+:}${entry}"
    done
    export "${variable}=${retained}"
  done
  runtime_source_setup "${setup_file}"
}

# Locate the install prefix that owns a ROS package without sourcing unrelated overlays.
runtime_find_package_setup() {
  local package_name="$1"
  local requested_setup="${2:-}"
  local search_roots="${RUNTIME_OVERLAY_SEARCH_ROOTS:-${HOME:-}:/home:/opt}"
  local marker prefix setup_file search_root
  local -a matches=()
  local -a roots=()

  if [[ -n "${requested_setup}" ]]; then
    [[ -f "${requested_setup}" && -r "${requested_setup}" ]] || {
      runtime_die "configured setup for ${package_name} is unreadable: ${requested_setup}"
      return 1
    }
    printf '%s\n' "${requested_setup}"
    return 0
  fi
  if runtime_package_prefix "${package_name}" >/dev/null; then
    return 0
  fi

  IFS=: read -r -a roots <<<"${search_roots}"
  for search_root in "${roots[@]}"; do
    [[ -n "${search_root}" && -d "${search_root}" ]] || continue
    while IFS= read -r marker; do
      prefix="${marker%/share/ament_index/resource_index/packages/${package_name}}"
      setup_file="${prefix}/setup.bash"
      if [[ -r "${setup_file}" && ! " ${matches[*]} " =~ " ${setup_file} " ]]; then
        matches+=("${setup_file}")
      fi
    done < <(
      find "${search_root}" -maxdepth 8 -type f \
        -path "*/share/ament_index/resource_index/packages/${package_name}" \
        -print 2>/dev/null
    )
  done

  case "${#matches[@]}" in
    0)
      runtime_die \
        "ROS package ${package_name} is not visible and no owning overlay was found"
      return 1
      ;;
    1)
      printf '%s\n' "${matches[0]}"
      ;;
    *)
      printf '[runtime-discovery] ERROR: multiple overlays provide %s:\n' \
        "${package_name}" >&2
      printf '  %s\n' "${matches[@]}" >&2
      runtime_die "remove stale overlays or select one with the documented environment override"
      return 1
      ;;
  esac
}

# Explicit selection outranks an already visible package. Otherwise keep the current overlay.
runtime_ensure_package() {
  local package_name="$1"
  local requested_setup="${2:-}"
  local setup_file overlay_root

  setup_file="$(
    runtime_find_package_setup "${package_name}" "${requested_setup}"
  )" || return 1
  [[ -n "${setup_file}" ]] || return 0
  if [[ -n "${requested_setup}" ]]; then
    overlay_root="$(runtime_package_overlay_root "${package_name}" "${setup_file}")" || return 1
    runtime_source_overlay_first "${setup_file}" "${overlay_root}" || return
    runtime_checked_package_prefix "${package_name}" "${overlay_root}" >/dev/null || return 1
    return 0
  fi
  runtime_source_setup "${setup_file}" || return
  runtime_package_prefix "${package_name}" >/dev/null || {
    runtime_die "${package_name} is still unavailable after sourcing ${setup_file}"
    return 1
  }
}

# Verify MAVROS's actual clock stream: 2.15.1 may ignore plugin YAML and default to 0 Hz.
# Only restore a disabled MAVLINK rate; preserve positive operator-selected rates and modes.
runtime_ensure_mavros_timesync() {
  local mode="" rate="" attempt
  for attempt in {1..5}; do
    if mode="$(timeout 10 ros2 param get --no-daemon --spin-time 2 --timeout 5 --hide-type /mavros/time timesync_mode 2>/dev/null)"; then
      break
    fi
    sleep 1
  done
  [[ "${mode}" == MAVLINK ]] || {
    runtime_die "MAVROS time plugin unavailable or timesync_mode is not MAVLINK: ${mode}"
    return 1
  }
  rate="$(timeout 10 ros2 param get --no-daemon --spin-time 2 --timeout 5 --hide-type /mavros/time timesync_rate)" || return 1
  if [[ "${rate}" == "0.0" || "${rate}" == "0" ]]; then
    printf '[runtime-discovery] enabling MAVROS TIMESYNC at 10 Hz (plugin YAML was not effective)\n'
    timeout 10 ros2 param set --no-daemon --spin-time 2 --timeout 5 /mavros/time timesync_rate 10.0 || return 1
    rate="$(timeout 10 ros2 param get --no-daemon --spin-time 2 --timeout 5 --hide-type /mavros/time timesync_rate)" || return 1
  fi
  [[ "${rate}" =~ ^[0-9]+([.][0-9]+)?$ ]] &&
    awk -v rate="${rate}" 'BEGIN {exit !(rate > 0)}' || {
      runtime_die "MAVROS timesync_rate did not become positive: ${rate}"
      return 1
    }
  # A successful parameter reply alone does not prove that the FCU clock is available.
  timeout 15 ros2 topic echo --no-daemon --qos-profile sensor_data --once \
    --filter 'm.remote_timestamp_ns > 0' \
    /mavros/timesync_status mavros_msgs/msg/TimesyncStatus >/dev/null || {
      runtime_die "no valid FCU TIMESYNC received within 15 s; check MAVROS and the FCU link"
      return 1
    }
  printf '[runtime-discovery] FCU TIMESYNC verified (configured rate=%s Hz)\n' "${rate}"
}

# Print a serial candidate only when the current user can open it read/write.
runtime_print_fcu_device() {
  local candidate="$1"
  if [[ ! -r "${candidate}" || ! -w "${candidate}" ]]; then
    runtime_die \
      "FCU device is not readable and writable by the current user: ${candidate}"
    return 1
  fi
  printf '%s\n' "${candidate}"
}

# Resolve a stable FCU serial path; ambiguous hardware is rejected rather than guessed.
runtime_detect_fcu_device() {
  local requested_device="${1:-}"
  local dev_root="${RUNTIME_DEV_ROOT:-/dev}"
  local candidate canonical
  local -a stable_candidates=()
  local -a raw_candidates=()
  local -a canonical_seen=()

  if [[ -n "${requested_device}" ]]; then
    [[ -e "${requested_device}" ]] || {
      runtime_die "configured FCU device does not exist: ${requested_device}"
      return 1
    }
    runtime_print_fcu_device "${requested_device}" || return 1
    return 0
  fi

  for candidate in "${dev_root}"/serial/by-id/*; do
    [[ -e "${candidate}" ]] || continue
    stable_candidates+=("${candidate}")
  done
  if ((${#stable_candidates[@]} == 1)); then
    runtime_print_fcu_device "${stable_candidates[0]}" || return 1
    return 0
  fi
  if ((${#stable_candidates[@]} > 1)); then
    printf '[runtime-discovery] ERROR: multiple stable serial devices found:\n' >&2
    printf '  %s\n' "${stable_candidates[@]}" >&2
    runtime_die "refusing to guess which serial device is the flight controller"
    return 1
  fi

  for candidate in \
    "${dev_root}"/ttyTHS* "${dev_root}"/ttyACM* "${dev_root}"/ttyUSB*; do
    [[ -e "${candidate}" ]] || continue
    canonical="$(readlink -f "${candidate}" 2>/dev/null || printf '%s' "${candidate}")"
    if [[ ! " ${canonical_seen[*]} " =~ " ${canonical} " ]]; then
      canonical_seen+=("${canonical}")
      raw_candidates+=("${candidate}")
    fi
  done
  case "${#raw_candidates[@]}" in
    0)
      runtime_die "no FCU serial device found below ${dev_root}"
      return 1
      ;;
    1)
      runtime_print_fcu_device "${raw_candidates[0]}"
      ;;
    *)
      printf '[runtime-discovery] ERROR: multiple serial candidates found:\n' >&2
      printf '  %s\n' "${raw_candidates[@]}" >&2
      runtime_die "refusing to guess which serial device is the flight controller"
      return 1
      ;;
  esac
}
