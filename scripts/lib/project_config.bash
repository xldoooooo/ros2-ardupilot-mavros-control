#!/usr/bin/env bash
# Load one aircraft profile for both foreground and systemd service entry points.

# Export only the selected source paths; installed parameter copies are never selected.
project_config_load() {
  local config_project_root="$1"
  local selector="${config_project_root}/config/aircraft.local.env"
  local selected_id=simulation
  local line
  # Keep the ID literal; remove only a matched pair of surrounding quotes.
  local assignment="^[[:space:]]*(export[[:blank:]]+)?AIRCRAFT_ID[[:blank:]]*=[[:blank:]]*([\"']?)([A-Za-z0-9_-]+)([\"']?)[[:space:]]*$"
  if [[ -e "${selector}" || -L "${selector}" ]]; then
    [[ -f "${selector}" && -r "${selector}" ]] || {
      echo "[config] Unreadable AIRCRAFT_ID selector: ${selector}" >&2; return 1;
    }
    selected_id=""
    while IFS= read -r line || [[ -n "${line}" ]]; do
      line="${line%%#*}"
      [[ "${line}" =~ ^[[:space:]]*$ ]] && continue
      if [[ -n "${selected_id}" || ! "${line}" =~ ${assignment} ||
            "${BASH_REMATCH[2]}" != "${BASH_REMATCH[4]}" ]]; then
        echo "[config] Expected one valid AIRCRAFT_ID assignment in ${selector}" >&2; return 1
      fi
      selected_id="${BASH_REMATCH[3]}"
    done < "${selector}"
  fi
  [[ -n "${selected_id}" ]] || {
    echo "[config] Missing AIRCRAFT_ID in ${selector}" >&2; return 1;
  }
  export AIRCRAFT_ID="${selected_id}"
  export AIRCRAFT_CONFIG_DIR="${config_project_root}/config/aircraft/${selected_id}"
  [[ -d "${AIRCRAFT_CONFIG_DIR}" ]] || {
    echo "[config] Missing aircraft profile: ${AIRCRAFT_CONFIG_DIR}" >&2; return 1;
  }
  runtime_source_environment_file "${AIRCRAFT_CONFIG_DIR}/onboard.env" || return
  runtime_source_environment_file "${config_project_root}/config/host.local.env" || return
  # Old host overrides must not redirect only part of the stack to another aircraft.
  export AIRCRAFT_ID="${selected_id}"
  export AIRCRAFT_CONFIG_DIR="${config_project_root}/config/aircraft/${selected_id}"
  export ONBOARD_WORKSPACE="${config_project_root}"
  export ONBOARD_ENV_FILE="${AIRCRAFT_CONFIG_DIR}/onboard.env"
  export NAVIGATION_ENV_FILE="${AIRCRAFT_CONFIG_DIR}/navigation.env"
  export ODIN_EXTRINSICS_FILE="${AIRCRAFT_CONFIG_DIR}/odin_extrinsics.yaml"
  export ONBOARD_CONTROL_CONFIG="${AIRCRAFT_CONFIG_DIR}/control.yaml"
  export AVOIDANCE_CONFIG_FILE="${AIRCRAFT_CONFIG_DIR}/avoidance/planner.yaml"
  export MAVROS_CONFIG_FILE="${AIRCRAFT_CONFIG_DIR}/mavros/apm_config.yaml"
  export ODIN_CALIB_DIR="${AIRCRAFT_CONFIG_DIR}/odin/calibration"
  export VIDEO_SERVICE_ONBOARD_CONFIG="${AIRCRAFT_CONFIG_DIR}/video/camera.conf"
  export VIDEO_SERVICE_LENS_CONFIG="${AIRCRAFT_CONFIG_DIR}/video/lens.conf"
  export CORRECTION_ENV_FILE="${AIRCRAFT_CONFIG_DIR}/correction.env"
  export CORRECTION_CONFIG_DIR="${AIRCRAFT_CONFIG_DIR}/correction"
  export PYTHONPATH="${config_project_root}${PYTHONPATH:+:${PYTHONPATH}}"
  printf '[config] aircraft=%s directory=%s\n' "${AIRCRAFT_ID}" "${AIRCRAFT_CONFIG_DIR}" >&2
}
