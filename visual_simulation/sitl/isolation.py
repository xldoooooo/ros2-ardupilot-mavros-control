"""Fail-closed local SITL launch and explicit preflight checks, without SSH or services."""

from __future__ import annotations

import json
import os
import signal
import socket
import subprocess
import sys
from pathlib import Path

from ..recording import ROOT

DOMAIN = 231  # The project's simulation-only ROS domain.
FCU_URL = "tcp://127.0.0.1:5762"
STACK = ROOT / "visual_simulation/local/stack"
# Keep even the ROS shared-memory transport private. No non-loopback devices exist.
_BOOT = """
ip link set lo up
mount -t tmpfs -o mode=1777 tmpfs /dev/shm
source /opt/ros/jazzy/setup.bash
source "$VISUAL_SIM_STACK/install/local_setup.bash"
export PYTHONPATH="$VISUAL_SIM_STACK:$VISUAL_SIM_STACK/correction_service:$PYTHONPATH"
exec "$1" -m visual_simulation.sitl.mission
"""


def workspace():
    """Use one consistent overlay including its Python source and native sidecars."""
    default = STACK if STACK.is_dir() else ROOT
    return Path(os.environ.get("VISUAL_SIM_STACK", default)).expanduser().resolve()


def local_env():
    """Start with an allowlist. Do not inherit remote DDS peers, host or media profiles."""
    return {
        "PATH": "/usr/local/bin:/usr/bin:/bin",
        "HOME": os.environ["HOME"],
        "LANG": "C.UTF-8",
        "ROS_DOMAIN_ID": str(DOMAIN),
        "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
        "VISUAL_SIM_STACK": str(workspace()),
        "PYTHONUNBUFFERED": "1",
        "MAVLINK20": "1",
    }


def launch(spec):
    """Pass resolved inputs to a worker in private network, IPC, mount and PID namespaces."""
    env = local_env()
    base = Path(os.environ.get("ARDUPILOT_ROOT", ROOT.parent / "ardupilot")).expanduser().resolve()
    if not (base / "build/sitl/bin/arducopter").is_file():
        raise FileNotFoundError(f"缺少本地 ArduCopter SITL，请设置 ARDUPILOT_ROOT，当前为 {base}")
    if not (workspace() / "install/local_setup.bash").is_file():
        raise FileNotFoundError("请先运行 bash visual_simulation/build_sitl.sh")
    spec["ardupilot"] = str(base)
    cmd = [
        "unshare",
        "--map-root-user",
        "--net",
        "--ipc",
        "--mount",
        "--pid",
        "--fork",
        "--kill-child",
        "--mount-proc",
        "--",
        "bash",
        "-ec",
        _BOOT,
        "sitl",
        sys.executable,
    ]
    process = subprocess.Popen(cmd, cwd=ROOT, env=env, stdin=subprocess.PIPE, start_new_session=True)
    # A closed pipe, including a disappearing GUI, requests orderly simulation shutdown.
    try:
        process.stdin.write((json.dumps(spec, allow_nan=False) + "\n").encode())
        process.stdin.flush()
        return process.wait()
    except KeyboardInterrupt:
        process.stdin.close()
        try:
            return process.wait(timeout=65)
        except (KeyboardInterrupt, subprocess.TimeoutExpired):
            process.kill()  # unshare --kill-child owns this fresh namespace.
            process.wait()
            return 130
    finally:
        process.stdin.close()
        if process.poll() is None:
            process.send_signal(signal.SIGTERM)
            process.wait()


def check_namespace():
    """Reject a direct or polluted worker invocation before importing ROS."""
    if (
        os.getpid() != 1
        or os.getuid() != 0
        or [name for _, name in socket.if_nameindex()] != ["lo"]
        or subprocess.check_output(["ip", "route"]).strip()
        or os.environ.get("ROS_DOMAIN_ID") != str(DOMAIN)
        or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
        or any(
            os.environ.get(k)
            for k in ("ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER", "ROS_LOCALHOST_ONLY", "CYCLONEDDS_URI")
        )
    ):
        raise RuntimeError("只允许在隔离的本机 SITL 工作进程中使用该入口")


def verify_sockets(processes, controller, node):
    """Check both sides of the established FCU socket and exclude external channels."""
    check_namespace()
    if (
        controller.domain_id != DOMAIN
        or controller.discovery_range != "LOCALHOST"
        or node.context.get_domain_id() != DOMAIN
    ):
        raise RuntimeError("仿真 ROS context 不匹配")
    links = subprocess.check_output(["ss", "-Hntp", "state", "established"], text=True)
    # Check MAVROS and the SITL telemetry/parameter link in both directions.
    for key, port, port_column in (
        ("sitl", 5762, 2),
        ("mavros", 5762, 3),
        ("sitl", 5760, 2),
        ("telemetry", 5760, 3),
    ):
        pid = os.getpid() if key == "telemetry" else processes[key].pid
        if not any(
            f"pid={pid}," in row and row.split()[port_column] == f"127.0.0.1:{port}"
            for row in links.splitlines()
        ):
            raise RuntimeError(f"未核实 {key} 端点或归属进程 {pid}\n{links}")
    datagrams = subprocess.check_output(["ss", "-Hnup", "state", "established"], text=True)
    for kind, connections in (("TCP", links), ("UDP", datagrams)):
        for line in connections.splitlines():
            if any(not value.startswith(("127.", "[::1]:")) for value in line.split()[2:4]):
                raise RuntimeError(f"存在非回环 {kind} 通道 {line}")
    # The thin ground client can subscribe to media status. There must be no media
    # producers, upstream connections or external transports in this namespace.
    nodes = sorted(node.get_node_names())
    if any(any(name in n.lower() for name in ("video_service", "mediamtx", "upstream")) for n in nodes):
        raise RuntimeError("意外的媒体或上位机 ROS 节点")
    return {
        "domain": DOMAIN,
        "discovery": "LOCALHOST",
        "fcu_url": FCU_URL,
        "links": links,
        "udp": datagrams,
        "nodes": nodes,
        "devices": ["lo"],
        "upstream": False,
        "media": False,
    }
