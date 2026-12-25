#!/usr/bin/env bash
# Run the independent downcam recorder with the selected aircraft's ROS environment.
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.."
source scripts/lib/runtime_common.bash
source scripts/lib/project_config.bash
project_config_load "$PWD"
runtime_source_setup /opt/ros/jazzy/setup.bash
runtime_source_setup install/local_setup.bash
export PYTHONPATH="$PWD/correction_service:$PWD:${PYTHONPATH:-}"
if [[ "${1:-}" == --check ]]; then
    command -v v4l2-ctl >/dev/null
    if ! command -v ffmpeg >/dev/null; then
        echo '未安装 FFmpeg，下视直播不可用，录像仍可使用。' >&2
    fi
    exec .venv/bin/python - <<'PY'
import av
from video_service.downcam_node import config_dir, load_camera_profile
from correction_interfaces.msg import TagObservation
from correction_service.shared_camera import Reader

profile = config_dir()
if profile.name == 'simulation':
    raise SystemExit('请先选择机载档案')
print(profile.name, load_camera_profile(profile / 'correction').camera.device, 'PyAV', av.__version__)
PY
fi
if [[ "${ROS_LOCALHOST_ONLY:-0}" == 1 ]]; then export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; fi
unset ROS_LOCALHOST_ONLY
runtime_wait_for_lan_ipv4
exec .venv/bin/python -m video_service.downcam_node
