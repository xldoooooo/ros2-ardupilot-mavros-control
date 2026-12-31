#!/usr/bin/env bash
# Rebuild an unmodified checkout without the platform or its artifacts.
# The original straight SITL regression runs in its own loopback-only namespace.
set -eo pipefail
cd "$(dirname "$0")/.."
project="$PWD"
ap="${ARDUPILOT_ROOT:-$project/../ardupilot}"
mkdir -p visual_simulation/local
work="$(mktemp -d "$project/visual_simulation/local/original-XXXXXXXX")"
echo "$work"
mkdir -p "$work"/{home,standalone,ardupilot/ArduCopter,ardupilot/Tools,ardupilot/build/sitl/bin}
revision="$(git rev-parse --verify "${1:-HEAD}^{commit}")"
printf '%s\n' "$revision" > "$work/commit"
git archive "$revision" src ground_station_core config/aircraft/simulation project_configuration.py \
    video_service scripts tests/build_native.sh tests/flight/sitl_avoidance_scenarios.py \
    'requirements-gui*.txt' |
    tar -xf - -C "$work/standalone"
cp -a "$ap/Tools/autotest" "$work/ardupilot/Tools/"
cp "$ap/build/sitl/bin/arducopter" "$work/ardupilot/build/sitl/bin/"
cp visual_simulation/sitl/legacy_gate.py "$work/home/"
cd "$work/standalone"
# No inherited AMENT, CMake, Python or site-specific airframe overlays.
clean=(env -i HOME="$work/home" USER="$USER" LANG=C.UTF-8 PATH=/usr/local/bin:/usr/bin:/bin)
# Reuse installed dependencies offline, excluding the platform and plotter.
# A plain --system-site-packages venv would inherit the host's Matplotlib.
"${clean[@]}" "$project/.venv/bin/python" -I -m venv --without-pip .venv
"${clean[@]}" "$project/.venv/bin/python" -I - <<'PY'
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
"${clean[@]}" PATH="$PWD/.venv/bin:/usr/local/bin:/usr/bin:/bin" \
    ROS_DOMAIN_ID=231 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST SITL_RITW_TERMINAL=/bin/bash \
    LIBGL_ALWAYS_SOFTWARE=1 GROUND_STATION_SIM_VEHICLE="$work/ardupilot/Tools/autotest/sim_vehicle.py" \
    unshare --map-root-user --net --ipc --mount --pid --fork --kill-child --mount-proc -- bash -ec '
    ip link set lo up
    mount -t tmpfs -o mode=1777 tmpfs /dev/shm
    mount -t tmpfs -o mode=1777 tmpfs /tmp
    ip -br address
    test -z "$(ip route)" && test "$(ip -o link show | wc -l)" = 1 || exit 2
    source /opt/ros/jazzy/setup.bash
    source install/local_setup.bash
    .venv/bin/python -c "import importlib.util as u; assert not u.find_spec(\"visual_simulation\") and not u.find_spec(\"matplotlib\"); import guided_interfaces; print(guided_interfaces.__path__)"
    # Keep a parent for Xvfb, whose ready signal is suppressed when its parent is PID 1.
    xvfb-run -a .venv/bin/python -u "$HOME/legacy_gate.py" tests/flight/sitl_avoidance_scenarios.py --scenario straight --output "$HOME/straight.json"
    test -s "$HOME/gate.json"
    test -s "$HOME/straight.json"
' | tee "$work/straight.log"
