"""Fail-closed local SITL launch and explicit preflight checks, without SSH or services."""

from __future__ import annotations

import json
import os
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

from ..recording import ROOT, write_json

DOMAIN = 231  # The project's simulation-only ROS domain.
FCU_URL = "tcp://127.0.0.1:5762"
STACK = ROOT / "visual_simulation/local/stack"
# The supervisor and the isolated worker keep this same lock until both have exited.
CONTROL_LOCK = STACK.parent / ".sitl-control.lock"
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


def planner_available():
    """Check the selected overlay. The isolated launch still verifies actual services."""
    root = workspace()
    try:
        planner = Path((root / "planner-root").read_text(encoding="utf8").strip())
    except (OSError, ValueError):
        return False
    return ((planner / "install/path_planning/lib/path_planning/path_planning_node").is_file()
            and (root / "install/avoidance_bridge/lib/avoidance_bridge/avoidance_bridge_node").is_file())


def runtime_paths(backend):
    """Check only the files required for this local simulation, without opening any sockets."""
    base = Path(os.environ.get("ARDUPILOT_ROOT", ROOT.parent / "ardupilot")).expanduser().resolve()
    paths = {}
    missing = []
    if not (base / "build/sitl/bin/arducopter").is_file():
        missing.append(f"缺少本地 ArduCopter SITL，请设置 ARDUPILOT_ROOT，当前为 {base}")
    if not (workspace() / "install/local_setup.bash").is_file():
        missing.append("请先运行 bash visual_simulation/build_sitl.sh")
    if backend == "ue":
        # Never forward a desktop, observer port or remote DDS configuration.
        for key in ("VISUAL_SIM_UE", "VISUAL_SIM_UE_DATA"):
            value = os.environ.get(key)
            path = Path(value).expanduser().resolve() if value else None
            if not path or not (path.is_dir() if key.endswith("_DATA") else path.is_file() and os.access(path, os.X_OK)):
                missing.append(f"UE 传感器需要有效的本机路径 {key}")
            else:
                paths[key] = str(path)
    return base, paths, missing


def _control_lock():
    """Exclude simultaneous automatic and manual hosts even before a worker is ready."""
    import fcntl

    CONTROL_LOCK.parent.mkdir(parents=True, exist_ok=True)
    lock = CONTROL_LOCK.open("a")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as exc:
        lock.close()
        raise RuntimeError("已有 V5 手动会话或自动实验持有控制权，请先结束原会话并等待收尾") from exc
    return lock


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


def spawn(spec, *, control=None):
    """Pass resolved inputs to a worker in private network, IPC, mount and PID namespaces."""
    env = local_env()
    base, paths, missing = runtime_paths(spec["experiment"]["video"]["backend"])
    if missing:
        raise FileNotFoundError(" · ".join(missing))
    env.update(paths)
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
    inherited = ()
    if control is not None:
        inherited = (control.fileno(),)
        spec["station_fd"] = control.fileno()
    # flock follows the shared file description. Closing the launcher's copy
    # cannot release the lease while unshare is waiting for the worker to exit.
    with _control_lock() as lock:
        process = subprocess.Popen(cmd, cwd=ROOT, env=env, stdin=subprocess.PIPE,
                                   start_new_session=True, pass_fds=(*inherited, lock.fileno()))
    # A closed pipe, including a disappearing GUI, requests orderly simulation shutdown.
    try:
        process.stdin.write((json.dumps(spec, allow_nan=False) + "\n").encode())
        process.stdin.flush()
    except BaseException:
        process.stdin.close()
        process.wait()
        raise
    return process


def worker_result(path, code):
    """Only the owner that waited for this namespace may mark an unfinished record interrupted."""
    path = Path(path) / "manifest.json"
    if not path.is_file():
        return None, code or 1
    state = json.loads(path.read_text())
    # Early failures can have an error message before their first status field.
    if not isinstance(state, dict) or not (state.get("status") or state.get("error")):
        raise ValueError("仿真进程退出后找不到有效的航次清单")
    if state.get("status") == "running":
        state.update(status="interrupted", finished_ns=time.time_ns(),
                     error=f"隔离进程异常退出，返回码 {code}，缺少终态与清理回执")
        write_json(path, state)
        code = code or 1
    return state, code


def launch(spec):
    """Run an autonomous experiment. No station command channel is inherited."""
    process = spawn(spec)
    try:
        return process.wait()
    except KeyboardInterrupt:
        try:
            process.stdin.close()
            # LAND and media verification have separate deadlines. Archiving can
            # take longer still and must not be cut short by a launcher timer.
            print("已请求停止本轮 SITL，正在等待保护降落、录像核验和日志回拷。"
                  "再次按 Ctrl+C 将强制中止，可能丢失记录。", file=sys.stderr, flush=True)
            return process.wait()
        except KeyboardInterrupt:
            process.kill()  # unshare --kill-child owns this fresh namespace.
            print("再次收到中止请求，已强制停止本轮隔离 SITL。", file=sys.stderr, flush=True)
            process.wait()
            return 130
    finally:
        process.stdin.close()
        if process.poll() is None:
            process.send_signal(signal.SIGTERM)
            process.wait()


def check_namespace():
    """Reject a direct or polluted worker invocation before importing ROS."""
    if os.getpid() != 1:
        raise RuntimeError("只允许在隔离的本机 SITL 工作进程中使用该入口")
    check_network()


def check_network():
    """Child processes share the verified, loopback-only network but are not PID 1."""
    if (
        os.getuid() != 0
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
    # Match the *same* connection in both directions, including the ephemeral port.
    for port, peer in ((5762, processes["mavros"].pid), (5760, os.getpid())):
        address = f"127.0.0.1:{port}"
        servers = [row for row in links.splitlines() if row.split()[2] == address]
        clients = [row for row in links.splitlines() if row.split()[3] == address]
        if (len(servers) != 1 or len(clients) != 1
                or f'pid={processes["sitl"].pid},' not in servers[0]
                or f"pid={peer}," not in clients[0]
                or servers[0].split()[3] != clients[0].split()[2]):
            raise RuntimeError(f"未核实 {address} 唯一端点或归属进程\n{links}")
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
