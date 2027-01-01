"""Fail-closed local SITL launch and explicit preflight checks, without SSH or services."""

from __future__ import annotations

import json
import os
import re
import select
import signal
import socket
import stat
import subprocess
import sys
import threading
import time
from contextlib import nullcontext
from pathlib import Path

from ..recording import ROOT, write_json

DOMAIN = 231  # The project's simulation-only ROS domain.
FCU_URL = "tcp://127.0.0.1:5762"
STACK = ROOT / "visual_simulation/local/stack"
# The supervisor and the isolated worker keep this same lock until both have exited.
CONTROL_LOCK = STACK.parent / ".sitl-control.lock"
# Keep even the ROS shared-memory transport private. No non-loopback devices exist.
PRIVATE_TMP = "/dev/shm/sitl-tmp"  # Recreated inside each worker's mount namespace.
# Ubuntu may attach a userns permission only to the installed, root-owned copy.
_LAUNCHER = Path(__file__).with_name("enter_namespace.sh")
_INSTALLED = Path("/usr/local/libexec/ros2-ardupilot-sitl")
# Standard system locations after the checkout's sibling and user installations.
_ARDUPILOT_SYSTEM_ROOTS = (Path("/opt/ardupilot"), Path("/usr/local/src/ardupilot"))


def _namespace_command():
    """Use the exact same script on unrestricted hosts and AppArmor desktops."""
    try:
        entry = _INSTALLED.lstat()
    except FileNotFoundError:
        # Source deployments may not retain executable bits.
        return ["/bin/bash", "-p", str(_LAUNCHER)]
    if (not stat.S_ISREG(entry.st_mode) or entry.st_uid != 0 or stat.S_IMODE(entry.st_mode) != 0o750
            or not os.access(_INSTALLED, os.R_OK | os.X_OK)):
        raise RuntimeError(f"请核对隔离启动器的所有者和权限 · {_INSTALLED}")
    if _INSTALLED.read_bytes() != _LAUNCHER.read_bytes():
        raise RuntimeError("隔离启动器版本不符，请用 visual_simulation/install_sitl_profile.sh 卸载后重装")
    return [str(_INSTALLED)]


def workspace():
    """Use one consistent overlay including its Python source and native sidecars."""
    return Path(os.environ.get("VISUAL_SIM_STACK") or STACK).expanduser().resolve()


def probe_namespace():
    """Exercise the same mounts and namespaces without loading ROS or SITL."""
    result = subprocess.run(
        [*_namespace_command(), "--probe"], cwd=ROOT, env=local_env(),
        capture_output=True, text=True, check=False,
    )
    if result.returncode:
        detail = result.stderr.strip() or f"unshare 退出码 {result.returncode}"
        raise RuntimeError(
            f"无法建立私有用户、网络或共享内存命名空间，请核对本机权限和 AppArmor 策略 · {detail}\n"
            "Ubuntu 部署请参阅 docs/ground-station-deployment.md 的隔离仿真授权步骤"
        )


def planner_available():
    """Check the selected overlay. The isolated launch still verifies actual services."""
    root = workspace()
    try:
        planner = Path((root / "planner-root").read_text(encoding="utf8").strip())
    except (OSError, ValueError):
        return False
    return ((planner / "install/path_planning/lib/path_planning/path_planning_node").is_file()
            and (root / "install/avoidance_bridge/lib/avoidance_bridge/avoidance_bridge_node").is_file())


def _ardupilot_installation():
    """Select one complete binary/defaults pair. Never fall back from an explicit path."""
    if configured := os.environ.get("ARDUPILOT_ROOT"):
        roots = (Path(configured).expanduser(),)
    elif configured := os.environ.get("GROUND_STATION_SIM_VEHICLE"):
        # Historical host setting is a path under Tools/autotest. No script is required.
        roots = (Path(configured).expanduser().resolve().parent.parent.parent,)
    else:
        roots = (ROOT.parent / "ardupilot", Path.home() / "ardupilot", Path.home() / "ArduPilot",
                 *_ARDUPILOT_SYSTEM_ROOTS)
    incomplete = None
    for root in roots:
        base = root.resolve()
        issues = []
        copter = base / "build/sitl/bin/arducopter"
        if not copter.is_file() or not os.access(copter, os.X_OK):
            issues.append(f"缺少可执行的 ArduCopter SITL，请设置 ARDUPILOT_ROOT，当前为 {base}")
        defaults = base / "Tools/autotest/default_params/copter.parm"
        if not defaults.is_file() or not os.access(defaults, os.R_OK):
            issues.append(f"缺少 ArduCopter 默认参数 {defaults}")
        if not issues:
            return base, []
        # Report a partial installation in preference to an absent directory.
        if incomplete is None or len(issues) < len(incomplete[1]):
            incomplete = base, issues
    return incomplete


def runtime_paths(backend):
    """Check only the files required for this local simulation, without opening any sockets."""
    from .versions import check_stack, host_issues

    stack = workspace()
    # Pin the checked prefix even if a concurrent rebuild replaces local/stack.
    paths = {"VISUAL_SIM_STACK": str(stack)}
    base, missing = _ardupilot_installation()
    missing.extend(host_issues())
    try:
        check_stack(stack)
    except (OSError, ValueError, RuntimeError) as exc:
        missing.append(f"隔离栈 {stack} · {exc} · 请运行 bash visual_simulation/build_sitl.sh")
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


def flight_paths(spec, manual):
    """Allow manual UE imaging from a verified desktop install without changing the host environment."""
    backend = spec["experiment"]["video"]["backend"]
    if not manual or backend != "ue" or "VISUAL_SIM_UE" in os.environ or "VISUAL_SIM_UE_DATA" in os.environ:
        return runtime_paths(backend)
    base, paths, missing = runtime_paths("none")
    try:
        from ..twin.assets import installed_sensor

        paths.update(installed_sensor(spec["scene"]))
    except (OSError, ImportError, ValueError, KeyError, TypeError) as exc:
        missing.append(f"UE 成像安装不完整 · {exc}。也可指定 VISUAL_SIM_UE 和 VISUAL_SIM_UE_DATA")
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
        raise RuntimeError("已有 ground_station 手动会话或自动实验持有控制权，请先结束原会话并等待收尾") from exc
    return lock


def local_env():
    """Start with an allowlist. Do not inherit remote DDS peers, host or media profiles."""
    env = {
        "PATH": "/usr/local/bin:/usr/bin:/bin",
        "HOME": os.environ["HOME"],
        "LANG": "C.UTF-8",
        "ROS_DOMAIN_ID": str(DOMAIN),
        "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
        "VISUAL_SIM_STACK": str(workspace()),
        "PYTHONUNBUFFERED": "1",
    }
    # In WSL, Mesa's headless EGL device otherwise selects llvmpipe.
    if os.environ.get("GALLIUM_DRIVER") == "d3d12":
        env["GALLIUM_DRIVER"] = "d3d12"
        if adapter := os.environ.get("MESA_D3D12_DEFAULT_ADAPTER_NAME"):
            env["MESA_D3D12_DEFAULT_ADAPTER_NAME"] = adapter
    return env


class BatchWorkers:
    """One control lease for this batch's private workers. Only the parent handles Ctrl+C."""

    def __init__(self, jobs):
        self.jobs = jobs
        self.stopping = threading.Event()
        self._guard = threading.Lock()
        self._active = set()
        self._lease = None
        self._force = False

    def start(self, spec):
        """Share an open file description, never a process ID, command channel or namespace."""
        with self._guard:
            if self.stopping.is_set():
                return None
            if self._lease is None:
                self._lease = _control_lock()
        # The spec pipe may wait for the child to import modules. Other workers
        # must remain cancellable while this process is being created.
        process = spawn(spec, _lease=self._lease)
        with self._guard:
            self._active.add(process)
            if self.stopping.is_set():
                self._signal(process)
            return process

    def finished(self, process):
        with self._guard:
            self._active.remove(process)

    def _signal(self, process):
        if process.poll() is None:
            if self._force:
                process.kill()
            else:
                process.stdin.close()

    def stop(self):
        """Request orderly settlement first. A second explicit interrupt forces this batch only."""
        with self._guard:
            self._force = self.stopping.is_set()
            self.stopping.set()
            for process in self._active:
                self._signal(process)
        message = "已强制停止本批隔离实例" if self._force else "已停止派发，等待本批保护降落与归档。再次按 Ctrl+C 将强制中止"
        print(message, file=sys.stderr, flush=True)

    def close(self):
        if self._lease is not None:
            self._lease.close()


def spawn(spec, *, control=None, _lease=None, register=None):
    """Launch a private worker. A registered owner reaps it even if the spec pipe fails."""
    if control is not None and _lease is not None:
        raise ValueError("ground_station 手动控制不能加入自动批次")
    if "path" in spec and Path(spec["path"]).resolve().is_relative_to("/dev/shm"):
        raise ValueError("隔离 SITL 拥有私有 /dev/shm，记录目录请放在其他路径")
    env = local_env()
    base, paths, missing = flight_paths(spec, control is not None)
    # Only STOP or a half-close can arrive before the station receives its first grant.
    if control is not None and select.select([control], [], [], 0)[0]:
        return None
    if missing:
        raise FileNotFoundError(" · ".join(missing))
    env.update(paths)
    if _lease is not None:
        # Isolate renderer and tool preferences, including UE's Saved/Config.
        env["HOME"] = PRIVATE_TMP
    spec["ardupilot"] = str(base)
    cmd = [*_namespace_command(), "--worker"]
    inherited = ()
    if control is not None:
        inherited = (control.fileno(),)
        spec["station_fd"] = control.fileno()
    # flock follows the shared file description. Closing the launcher's copy
    # cannot release the lease while unshare is waiting for the worker to exit.
    with (_control_lock() if _lease is None else nullcontext(_lease)) as lock:
        process = subprocess.Popen(cmd, cwd=ROOT, env=env, stdin=subprocess.PIPE,
                                   start_new_session=True, pass_fds=(*inherited, lock.fileno()))
    # Publish the handle before a large spec can block on the worker's imports.
    registered = False
    try:
        if register is not None:
            register(process)
            registered = True
        process.stdin.write((json.dumps(spec, allow_nan=False) + "\n").encode())
        process.stdin.flush()
    except BaseException:
        if registered:
            raise
        try:
            process.stdin.close()
        except BrokenPipeError:
            # A buffered close can repeat the failed flush after an early exit.
            pass
        finally:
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
        if state.get("station_id"):
            state["archive_status"] = "interrupted"
        state.update(status="interrupted", finished_ns=time.time_ns(),
                     error=f"隔离进程异常退出，返回码 {code}，缺少终态与清理回执")
        write_json(path, state)
        code = code or 1
    return state, code


def launch(spec, *, batch=None):
    """Run an autonomous experiment. No station command channel is inherited."""
    process = spawn(spec) if batch is None else batch.start(spec)
    if process is None:
        return 130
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
        if batch is not None:
            batch.finished(process)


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
    rows = [line.split(maxsplit=4) for line in links.splitlines()]
    if any(len(row) < 4 for row in rows):
        raise RuntimeError(f"无法核实 TCP 端点归属\n{links}")
    # Match the *same* connection in both directions, including the ephemeral port.
    for port, peer in ((5762, processes["mavros"].pid), (5760, os.getpid())):
        address = f"127.0.0.1:{port}"
        servers = [row for row in rows if row[2] == address]
        clients = [row for row in rows if row[3] == address]
        # ss can list several processes for a shared socket. Require exactly the intended owner.
        if (len(servers) != 1 or len(clients) != 1
                or len(servers[0]) != 5 or len(clients[0]) != 5
                or re.findall(r"\bpid=(\d+),", servers[0][4]) != [str(processes["sitl"].pid)]
                or re.findall(r"\bpid=(\d+),", clients[0][4]) != [str(peer)]
                or servers[0][3] != clients[0][2]):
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
        "namespaces": {key: os.stat(f"/proc/self/ns/{key}").st_ino for key in ("net", "ipc", "mnt", "pid")},
        "discovery": "LOCALHOST",
        "fcu_url": FCU_URL,
        "links": links,
        "udp": datagrams,
        "nodes": nodes,
        "devices": ["lo"],
        "upstream": False,
        "media": False,
    }


class StopRequested(Exception):
    """The parent requested shutdown or its input pipe disappeared."""


def check_stop():
    """Observe the launcher's pipe during both sensor startup and mission execution."""
    if select.select([sys.stdin], [], [], 0)[0]:
        raise StopRequested
