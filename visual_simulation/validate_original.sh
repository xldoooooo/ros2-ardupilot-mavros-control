#!/usr/bin/env bash
# Rebuild an unmodified checkout without the platform or its artifacts.
# The original straight SITL regression runs in its own loopback-only namespace.
set -eo pipefail
cd "$(dirname "$0")/.."
project="$PWD"
ap="${ARDUPILOT_ROOT:-$project/../ardupilot}"
revision="$(git rev-parse --verify --end-of-options "${1:-HEAD}^{commit}")"
python="$project/.venv/bin/python"
system_path=/usr/local/bin:/usr/bin:/bin

# The installed launcher authorizes only the unified worker, never this old checkout.
# Probe the exact legacy sandbox before creating a copy or starting a build.
sandbox=(/usr/bin/unshare --map-root-user --net --ipc --mount --pid --fork --kill-child --mount-proc -- /bin/bash -ec '
    ip link set lo up
    mount -t tmpfs -o mode=1777 tmpfs /dev/shm
    mount -t tmpfs -o mode=1777 tmpfs /tmp
    routes="$(ip route)"
    test -z "$routes" && test "$(ip -o link show | wc -l)" = 1 || exit 2
    exec "$@"
' original)
if ! env -i PATH="$system_path" "${sandbox[@]}" /usr/bin/true; then
    echo "旧回归需要独立的 unshare 和私有挂载权限。隔离仿真专用授权不适用，已停止。" >&2
    exit 1
fi
autotest="$ap/Tools/autotest"
copter="$ap/build/sitl/bin/arducopter"
if [[ ! -x "$autotest/sim_vehicle.py" || ! -x "$copter" ]]; then
    echo "请检查 ARDUPILOT_ROOT 下的 sim_vehicle.py 与 ArduCopter SITL · $ap" >&2
    exit 1
fi
"$python" -IB - <<'PY'
from importlib.util import find_spec

if any(find_spec(name) is None for name in ("MAVProxy", "future")):
    raise SystemExit("旧回归需要 MAVProxy 和 future，请在项目 .venv 安装 requirements-gui.txt")
PY

# Use build_sitl.sh's 2 GB snapshot/build allowance plus 256 MiB for straight-flight
# logs and results. Measure the separate ArduPilot copy before the guard adds 25%.
tools_bytes="$(du -sb -- "$autotest/" | cut -f1)"
copter_bytes="$(stat -Lc %s -- "$copter")"
peak=$((2000000000 + 256 * 1024 * 1024 + tools_bytes + copter_bytes))
output="$project/visual_simulation/local"
guard="$project/visual_simulation/ue/StrawberrySim/Source/storage_guard.py"
token="$(< /proc/sys/kernel/random/uuid)"
"$python" -B "$guard" --claim "$token" --pid "$$" --write "$output" "$peak"
trap '"$python" -B "$guard" --release "$token"' EXIT
mkdir -p "$output"
work="$(mktemp -d "$output/original-XXXXXXXX")"
echo "$work"
mkdir -p "$work"/{home,tmp,standalone,ardupilot/ArduCopter,ardupilot/Tools,ardupilot/build/sitl/bin}
printf '%s\n' "$revision" > "$work/commit"
git archive "$revision" src ground_station_core config/aircraft/simulation project_configuration.py \
    video_service scripts tests/build_native.sh tests/flight/sitl_avoidance_scenarios.py \
    'requirements-gui*.txt' |
    tar -xf - -C "$work/standalone"
cp -a "$autotest/" "$work/ardupilot/Tools/autotest"
cp "$copter" "$work/ardupilot/build/sitl/bin/"
cp visual_simulation/sitl/legacy_gate.py "$work/home/"
cd "$work/standalone"
# No inherited AMENT, CMake, Python or site-specific airframe overlays.
clean=(env -i HOME="$work/home" USER="$USER" LANG=C.UTF-8 PATH="$system_path" TMPDIR="$work/tmp")
# Reuse installed dependencies offline, excluding the platform and plotter.
# A plain --system-site-packages venv would inherit the host's Matplotlib.
"${clean[@]}" "$python" -I -m venv --without-pip .venv
"${clean[@]}" "$python" -I - <<'PY'
from pathlib import Path
import sys

target = next(Path(".venv/lib").glob("python*/site-packages"))
for parent in map(Path, sys.path):
    if parent.name not in ("site-packages", "dist-packages") or not parent.is_dir():
        continue
    for package in parent.iterdir():
        if package.name.startswith(("visual_simulation", "matplotlib", "mpl_toolkits", "pylab", "__")):
            continue
        dest = target / package.name
        if package.suffix != ".pth" and not dest.exists() and not dest.is_symlink():
            dest.symlink_to(package)
PY
install -m 755 .venv/lib/python*/site-packages/MAVProxy/mavproxy.py .venv/bin/
"${clean[@]}" .venv/bin/python -c 'import importlib.util as u; assert not u.find_spec("matplotlib")'
"${clean[@]}" bash tests/build_native.sh --packages onboard_control guided_sim | tee "$work/build.log"
"${clean[@]}" PATH="$PWD/.venv/bin:$system_path" TMPDIR=/tmp \
    ROS_DOMAIN_ID=231 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST SITL_RITW_TERMINAL=/bin/bash \
    LIBGL_ALWAYS_SOFTWARE=1 GROUND_STATION_SIM_VEHICLE="$work/ardupilot/Tools/autotest/sim_vehicle.py" \
    "${sandbox[@]}" /bin/bash -ec '
    ip -br address
    source /opt/ros/jazzy/setup.bash
    source install/local_setup.bash
    .venv/bin/python -c "import importlib.util as u; assert not u.find_spec(\"visual_simulation\") and not u.find_spec(\"matplotlib\"); import guided_interfaces; print(guided_interfaces.__path__)"
    # Keep a parent for Xvfb, whose ready signal is suppressed when its parent is PID 1.
    xvfb-run -a .venv/bin/python -u "$HOME/legacy_gate.py" tests/flight/sitl_avoidance_scenarios.py --scenario straight --output "$HOME/straight.json"
    test -s "$HOME/gate.json"
    test -s "$HOME/straight.json"
' | tee "$work/straight.log"
