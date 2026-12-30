#!/usr/bin/env bash
# Print a scoped colcon build/test pair. Never source an overlay or run the commands.
set -euo pipefail

usage() {
  echo 'Usage: bash scripts/diagnostics/runtime_plan.sh ground|onboard|bridge|camera|full [--ros-distro humble|jazzy | --check]'
  echo 'Run from the checkout root. Ground targets ground_station. Full selects the existing onboard package set.'
  echo '--check inspects the current sourced environment without loading setup files or ROS modules.'
  echo 'These plans do not install dependencies, build external workspaces or start services.'
}

role="${1:-}"
case "${role}" in
  --help|-h) usage; exit 0 ;;
  ground|onboard|bridge|camera|full) shift ;;
  *) usage >&2; exit 2 ;;
esac
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)"
source "${root}/scripts/lib/runtime_common.bash"
if (( $# == 2 )) && [[ "$1" == --ros-distro && ( "$2" == humble || "$2" == jazzy ) ]]; then
  ROS_DISTRO="$2"
elif (( $# == 1 )) && [[ "$1" == --check ]]; then
  [[ -n "${ROS_DISTRO:-}" ]] || { runtime_die 'source the target ROS and workspace overlays first'; exit 1; }
elif (( $# != 0 )); then
  usage >&2
  exit 2
else
  # Planning can target a different installation. Checking must keep the actual shell.
  case "${role}" in
    ground) ROS_DISTRO="${GROUND_STATION_ROS_DISTRO:-${ROS_DISTRO:-}}" ;;
    onboard|bridge|full) ROS_DISTRO="${ONBOARD_ROS_DISTRO:-${ROS_DISTRO:-}}" ;;
  esac
fi
if [[ -z "${ROS_DISTRO:-}" ]]; then
  setup="$(runtime_detect_ros_setup)"
  ros_dir="${setup%/*}"
  ROS_DISTRO="${ros_dir##*/}"
fi
[[ "${ROS_DISTRO}" == humble || "${ROS_DISTRO}" == jazzy ]] || { usage >&2; exit 2; }

# Resolve distro-specific package names only after selecting the requested distribution.
source "${root}/scripts/lib/build_dependencies.bash"
bases=(src)
apt=()
case "${role}" in
  ground)
    packages=("${INTERFACE_PACKAGES[@]}" guided_sim)
    # ground_station uses its built-in scene. No external preview process is required.
    runtime=("${GROUND_ROS_PACKAGES[@]}")
    ;;
  onboard)
    packages=("${INTERFACE_PACKAGES[@]}" onboard_control)
    runtime=(mavros odin_ros_driver extnav_bridge)
    apt=("${CONTROL_BUILD_APT_PACKAGES[@]}")
    ;;
  bridge)
    packages=("${BRIDGE_PACKAGES[@]}")
    runtime=(path_planning)
    ;;
  camera)
    bases+=(correction_service)
    packages=(correction_interfaces correction_native correction_service)
    runtime=()
    apt=("${CORRECTION_BUILD_APT_PACKAGES[@]}")
    ;;
  full)
    bases+=(correction_service)
    packages=("${ONBOARD_BUILD_PACKAGES[@]}")
    runtime=(mavros odin_ros_driver extnav_bridge path_planning)
    apt=("${CONTROL_BUILD_APT_PACKAGES[@]}" "${CORRECTION_BUILD_APT_PACKAGES[@]}")
    ;;
esac

python="${root}/.venv/bin/python"
if [[ "${1:-}" == --check ]]; then
  [[ -x "${python}" ]] || { runtime_die "missing project Python: ${python}"; exit 1; }
  # Query the final ament search order, including missing packages, without invoking ros2.
  prefixes=()
  for name in "${packages[@]}" "${runtime[@]}"; do
    prefixes+=(--package "${name}" "$(runtime_package_prefix "${name}" || true)")
  done
  # Exclude sitecustomize, .pth hooks and the target overlay from the diagnostic's own imports.
  exec "${python}" -I -S -B "${root}/scripts/diagnostics/runtime_sources.py" \
    "${role}" --local "${packages[@]}" "${prefixes[@]}"
fi

# Shell-quote each argument, including virtual environments below paths with spaces.
print_command() {
  printf '%q' "$1"
  shift
  printf ' %q' "$@"
  printf '\n'
}

printf '# role=%s ROS=%s cwd=%q\n' "${role}" "${ROS_DISTRO}" "${root}"
printf '# Additional ROS packages: %s\n' "${runtime[*]:-none}"
printf '# Controller/correction development packages: %s\n' "${apt[*]:-none}"
selection=(--base-paths "${bases[@]}" --packages-select "${packages[@]}")
print_command "${python}" -m colcon build "${selection[@]}" --cmake-force-configure \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DAMENT_CMAKE_SYMLINK_INSTALL=OFF \
  "-DPython3_EXECUTABLE=${python}"
print_command "${python}" -m colcon test "${selection[@]}" --event-handlers console_direct+
