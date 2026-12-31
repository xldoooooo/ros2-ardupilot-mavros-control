#!/usr/bin/env bash
# Build and verify the complete ground station on Ubuntu 22.04/Humble or 24.04/Jazzy.

set -Eeuo pipefail

ground_setup_usage() {
  echo "Usage: scripts/ground/setup_ground_station.sh [--ui ground_station] [--with-sitl]"
  echo "--with-sitl also builds the private Jazzy flight stack from this checkout."
}

with_sitl=false
while (( $# )); do
  case "$1" in
    --help|-h) ground_setup_usage; exit 0 ;;
    --with-sitl) with_sitl=true; shift ;;
    --ui)
      [[ "${2:-}" == ground_station || "${2:-}" == v5 ]] || { ground_setup_usage >&2; exit 2; }
      shift 2 ;;
    *) ground_setup_usage >&2; exit 2 ;;
  esac
done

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
if "$with_sitl" && [[ "$ROS_DISTRO" != jazzy ]]; then
  echo "[ground-setup] --with-sitl requires ROS 2 Jazzy. Omit it for a ground-only install." >&2
  exit 1
fi
source "${project_root}/scripts/lib/build_dependencies.bash"
ros_packages=("${GROUND_ROS_PACKAGES[@]}")
if "$with_sitl"; then
  build_ensure_control_dependencies
  build_ensure_apt_packages util-linux mount iproute2
  ros_packages+=("${SITL_ROS_PACKAGES[@]}")
else
  # 离线回放直接编译算法，仅需控制器依赖中的 Eigen。
  build_ensure_apt_packages libeigen3-dev
fi
build_ensure_correction_dependencies
build_ensure_apt_packages python3-dev

# PySide6 requires the cursor library when using X11 or XWayland.
if [[ "$(dpkg-query -W -f='${Status}' libxcb-cursor0 2>/dev/null || true)" != 'install ok installed' ]]; then
  command sudo apt-get install -y --no-upgrade libxcb-cursor0
fi

for command in colcon cmake g++ python3 ros2; do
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
missing_packages=()
for package in "${ros_packages[@]}"; do
  ros2 pkg prefix "${package}" >/dev/null 2>&1 || missing_packages+=("${package}")
done
if ((${#missing_packages[@]} > 0)); then
  echo "[ground-setup] missing ROS packages: ${missing_packages[*]}" >&2
  echo "[ground-setup] install their ${ROS_DISTRO} packages after review, then rerun" >&2
  exit 1
fi

if [[ ! -x "${project_root}/.venv/bin/python3" ]]; then
  echo "[ground-setup] creating project Python environment: .venv"
  python3 -m venv --system-site-packages "${project_root}/.venv"
fi
"${project_root}/.venv/bin/python3" -m pip install -r requirements-gui.txt
if "$with_sitl"; then
  "${project_root}/.venv/bin/python3" -m pip install -r visual_simulation/sitl/requirements.txt
fi
./scripts/ground/build_free_flight.sh
if ! "${project_root}/.venv/bin/python3" -m visual_simulation.flight_log.build; then
  echo "[ground-setup] BIN 导入不可用，已有回放仍可打开。请重试 .venv/bin/python -m visual_simulation.flight_log.build" >&2
fi
# GPU drivers are host-specific; the relay can run with its software fallback.
echo "[ground-setup] GPU video driver setup: video_service/deploy/GROUND_VIDEO_DEPLOYMENT.md"

# 隔离仿真快照也含有 src；构建和测试都只发现地面站自己的源码。
"${project_root}/.venv/bin/python3" -m colcon build \
  --base-paths src correction_service \
  --packages-select "${GROUND_BUILD_PACKAGES[@]}" \
  --parallel-workers "$(nproc)" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE="${project_root}/.venv/bin/python3"

runtime_source_setup "${project_root}/install/setup.bash"
# 仅判定本轮测试结果，避免读取 build 中其他工作流遗留的报告。
"${project_root}/.venv/bin/python3" -m colcon test \
  --base-paths src correction_service \
  --packages-select "${GROUND_BUILD_PACKAGES[@]}" \
  --return-code-on-test-failure --event-handlers console_direct+

# 环境检查会创建 ROS 客户端。仅此进程走仿真域，由 RosSession 清除远端发现地址。
ROS_DOMAIN_ID=231 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  "${project_root}/.venv/bin/python3" ground_station.py --check-environment
"${project_root}/.venv/bin/python3" -m ground_station_core.startup
if "$with_sitl"; then
  bash visual_simulation/build_sitl.sh --source
  "${project_root}/.venv/bin/python" -m visual_simulation.sitl.versions
fi
echo "[ground-setup] setup passed. Run scripts/ground/start_ground_station.sh"
