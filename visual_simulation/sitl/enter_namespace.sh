#!/bin/bash -p
# Start only the private SITL sandbox. No caller-supplied shell command is accepted.
# The optional AppArmor rule is attached to a root-owned copy of this file.
set -eu
if [[ $# != 1 || ( $1 != --probe && $1 != --worker ) ]]; then
    echo "Usage: ros2-ardupilot-sitl --probe | --worker" >&2
    exit 2
fi

# Keep the parent's process handle and inherited control descriptors intact.
export PATH=/usr/local/bin:/usr/bin:/bin
exec /usr/bin/unshare --map-root-user --net --ipc --mount --pid --fork \
    --kill-child --mount-proc -- /bin/bash -epc '
    /usr/bin/ip link set lo up
    /usr/bin/mount -t tmpfs -o mode=1777 tmpfs /dev/shm
    [[ $1 != --probe ]] || exit 0
    export TMPDIR=/dev/shm/sitl-tmp
    mkdir -m 700 "$TMPDIR"
    source /opt/ros/jazzy/setup.bash
    source "${VISUAL_SIM_STACK:?}/install/local_setup.bash"
    export PYTHONPATH="$VISUAL_SIM_STACK:$VISUAL_SIM_STACK/correction_service:$PWD:$PYTHONPATH"
    exec "$PWD/.venv/bin/python" -P -m visual_simulation.sitl.mission
' sitl "$1"
