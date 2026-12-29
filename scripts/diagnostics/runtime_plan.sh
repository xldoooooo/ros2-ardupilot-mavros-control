#!/usr/bin/env bash
# Print a scoped colcon build/test pair. Never source an overlay or run the commands.
set -euo pipefail

usage() {
  echo 'Usage: bash scripts/diagnostics/runtime_plan.sh ground|onboard|bridge|camera|full [--ros-distro humble|jazzy]'
  echo 'Run from the checkout root. Full selects the existing onboard package set.'
  echo 'These plans do not install dependencies, build external workspaces or start services.'
}

role="${1:-}"
case "${role}" in
  --help|-h) usage; exit 0 ;;
  ground|onboard|bridge|camera|full) shift ;;
  *) usage >&2; exit 2 ;;
esac
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)"
if (( $# == 2 )) && [[ "$1" == --ros-distro && ( "$2" == humble || "$2" == jazzy ) ]]; then
  ROS_DISTRO="$2"
elif (( $# != 0 )); then
  usage >&2
  exit 2
elif [[ -z "${ROS_DISTRO:-}" ]]; then
  source "${root}/scripts/lib/runtime_common.bash"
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
    runtime=(tf2_ros "${LEGACY_PREVIEW_PACKAGES[@]}")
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
python="${root}/.venv/bin/python"
selection=(--base-paths "${bases[@]}" --packages-select "${packages[@]}")
print_command "${python}" -m colcon build "${selection[@]}" --cmake-force-configure \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DAMENT_CMAKE_SYMLINK_INSTALL=OFF \
  "-DPython3_EXECUTABLE=${python}"
print_command "${python}" -m colcon test "${selection[@]}" --event-handlers console_direct+
