#!/usr/bin/env bash
# Build and verify the complete ground station on Ubuntu 22.04/Humble or 24.04/Jazzy.

set -Eeuo pipefail

ground_setup_usage() {
  echo "Usage: scripts/ground/setup_ground_station.sh [--ui legacy|v5]"
  echo "Default (legacy) requires RViz2 and robot_state_publisher. V5 uses the built-in preview."
}

setup_ui=legacy
if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
  ground_setup_usage
  exit 0
elif (( $# == 2 )) && [[ "$1" == --ui && ( "$2" == legacy || "$2" == v5 ) ]]; then
  setup_ui="$2"
elif (( $# != 0 )); then
  ground_setup_usage >&2
  exit 2
fi

readonly project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
readonly runtime_helpers="${project_root}/scripts/lib/runtime_common.bash"
[[ -r "${runtime_helpers}" ]] || {
  echo "[ground-setup] runtime discovery helper is missing" >&2
  exit 1
}
# shellcheck disable=SC1090
source "${runtime_helpers}"
# Host dependency paths are local project settings, independent of aircraft profiles.
runtime_source_environment_file "${project_root}/config/host.local.env"

ros_setup="$(runtime_detect_ros_setup "${GROUND_STATION_ROS_DISTRO:-${PROJECT_ROS_DISTRO:-}}")" || exit 1
readonly ros_setup
runtime_source_setup "${ros_setup}"
source "${project_root}/scripts/lib/build_dependencies.bash"
build_ensure_control_dependencies
build_ensure_correction_dependencies

# PySide6 requires the cursor library when using X11 or XWayland.
if [[ "$(dpkg-query -W -f='${Status}' libxcb-cursor0 2>/dev/null || true)" != 'install ok installed' ]]; then
  command sudo apt-get install -y --no-upgrade libxcb-cursor0
fi

for command in colcon cmake g++ python3; do
  command -v "${command}" >/dev/null 2>&1 || {
    echo "[ground-setup] required command is missing: ${command}" >&2
    exit 1
  }
done

# 本机摄像头面板依赖系统媒体工具；MediaMTX 是架构相关文件，不随 Git 分发。
for command in ffmpeg ffprobe v4l2-ctl; do
  command -v "${command}" >/dev/null 2>&1 || {
    echo "[ground-setup] required media command is missing: ${command}" >&2
    echo "[ground-setup] install ffmpeg and v4l-utils, then rerun" >&2
    exit 1
  }
done
mediamtx_binary="$(command -v mediamtx || true)"
mediamtx_binary="${mediamtx_binary:-/usr/local/bin/mediamtx}"
if [[ ! -x "${mediamtx_binary}" ]]; then
  echo "[ground-setup] required MediaMTX is missing from PATH and /usr/local/bin" >&2
  echo "[ground-setup] install the matching architecture from video_service/README.md" >&2
  exit 1
fi
if ! mediamtx_version="$("${mediamtx_binary}" --version 2>/dev/null)"; then
  echo "[ground-setup] MediaMTX cannot run on this host; verify its CPU architecture" >&2
  exit 1
fi
echo "[ground-setup] MediaMTX ${mediamtx_version}"

cd "${project_root}"
./src/onboard_control/deploy/onboard_workspace.sh deps-check

required_packages=(tf2_ros)
if [[ "${setup_ui}" == legacy ]]; then
  required_packages+=(robot_state_publisher rviz2)
fi
missing_packages=()
for package in "${required_packages[@]}"; do
  ros2 pkg prefix "${package}" >/dev/null 2>&1 || missing_packages+=("${package}")
done
if ((${#missing_packages[@]} > 0)); then
  echo "[ground-setup] missing ROS packages: ${missing_packages[*]}" >&2
  echo "[ground-setup] install their ${ROS_DISTRO} packages after review, then rerun" >&2
  if [[ "${setup_ui}" == legacy ]]; then
    echo "[ground-setup] for V5 without RViz2 and robot_state_publisher, rerun with --ui v5" >&2
  fi
  exit 1
fi

if [[ ! -x "${project_root}/.venv/bin/python3" ]]; then
  echo "[ground-setup] creating project Python environment: .venv"
  python3 -m venv --system-site-packages "${project_root}/.venv"
fi
"${project_root}/.venv/bin/python3" -m pip install -r requirements-gui.txt
# GPU drivers are host-specific; the relay can run with its software fallback.
echo "[ground-setup] GPU video driver setup: video_service/deploy/GROUND_VIDEO_DEPLOYMENT.md"

"${project_root}/.venv/bin/python3" -m colcon build \
  --packages-select \
    guided_interfaces onboard_control guided_sim correction_interfaces correction_native correction_service \
  --parallel-workers "$(nproc)" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE="${project_root}/.venv/bin/python3"

runtime_source_setup "${project_root}/install/setup.bash"
"${project_root}/.venv/bin/python3" -m colcon test \
  --packages-select \
    guided_interfaces onboard_control guided_sim correction_interfaces correction_native correction_service \
  --event-handlers console_direct+
"${project_root}/.venv/bin/python3" -m colcon test-result --verbose

"${project_root}/.venv/bin/python3" ground_station.py --check-environment
"${project_root}/.venv/bin/python3" -m ground_station_core.startup
if [[ "${setup_ui}" == v5 ]]; then
  echo "[ground-setup] setup passed; V5: scripts/ground/start_ground_v5.sh"
else
  echo "[ground-setup] setup passed; legacy: scripts/ground/start_ground_legacy.sh; V5: scripts/ground/start_ground_v5.sh"
fi
