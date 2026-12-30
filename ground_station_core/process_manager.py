"""外部 ROS/SITL 进程的分组启动、日志记录、分级终止与残留校验。"""

from __future__ import annotations

import os
import re
import signal
import subprocess
import threading
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Iterable, TextIO

from .config import PROJECT_ROOT
from .event_log import EventLog, LogLevel


LOG_DIRECTORY = Path("/tmp/ros2_ardupilot_ground_station")
# surrogateescape 仅将无法解码的字节映射到此范围，正常文本中的 � 不会误报。
_INVALID_UTF8_BYTES = re.compile(r"[\udc80-\udcff]")


@dataclass
class ManagedProcess:
    """由地面站启动的独立进程组及其日志句柄。"""

    name: str
    process: subprocess.Popen
    command: tuple[str, ...]
    log_path: Path
    log_stream: TextIO | None
    process_group_id: int
    output_thread: threading.Thread | None = None

    @property
    def running(self) -> bool:
        """返回进程组领头进程是否仍在运行。"""
        return self.process.poll() is None

    def has_child_argument(self, argument: str) -> bool:
        """只在该启动器的直接子进程中核对完整参数，不扩大进程清理范围。"""
        expected = os.fsencode(argument)
        for children in Path(f"/proc/{self.process.pid}/task").glob("*/children"):
            try:
                pids = children.read_text().split()
            except OSError:
                continue
            for pid in pids:
                try:
                    argv = Path(f"/proc/{pid}/cmdline").read_bytes().split(b"\0")
                except OSError:
                    continue
                if expected in argv:
                    return True
        return False


@dataclass(frozen=True)
class CleanupReport:
    """一次清理操作的可审计结果。"""

    managed_stopped: int = 0
    stale_stopped: tuple[int, ...] = ()
    remaining: tuple[tuple[int, str], ...] = ()
    errors: tuple[str, ...] = ()

    @property
    def success(self) -> bool:
        """只有未发现残留且无终止错误时才算清理成功。"""
        return not self.remaining and not self.errors


def build_sourced_environment(
    setup_files: Iterable[Path],
    base_environment: dict[str, str] | None = None,
) -> dict[str, str]:
    """通过 bash source 多个 setup 文件，并返回可直接传给 Popen 的环境。"""
    setup_paths = tuple(Path(path).expanduser().resolve() for path in setup_files)
    missing = [str(path) for path in setup_paths if not path.is_file()]
    if missing:
        raise FileNotFoundError("缺少环境 setup 文件: " + ", ".join(missing))
    if not setup_paths:
        return dict(base_environment or os.environ)

    script = "set -e\nfor setup_file in \"$@\"; do source \"$setup_file\"; done\nenv -0"
    completed = subprocess.run(
        ["/bin/bash", "-c", script, "ground-station-env", *map(str, setup_paths)],
        env=dict(base_environment or os.environ),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False,
        timeout=15.0,
    )
    if completed.returncode != 0:
        detail = completed.stderr.decode("utf-8", errors="replace").strip()
        raise RuntimeError(f"加载 ROS 环境失败: {detail}")

    environment: dict[str, str] = {}
    for item in completed.stdout.split(b"\0"):
        if not item or b"=" not in item:
            continue
        key, value = item.split(b"=", 1)
        environment[key.decode(errors="surrogateescape")] = value.decode(
            errors="surrogateescape"
        )
    return environment


class ProcessSupervisor:
    """跟踪本项目仿真/预览进程，不扫描或终止任意 ROS 工作负载。"""

    # argv 只缩小检查范围；即使项目节点同名，也须独立核对进程归属。
    _PROJECT_EXECUTABLES = {
        "keyboard_vel_controller",
        "onboard_control_node",
        "pose_to_tf.py",
        "avoidance_preview.py",  # 地面只读预览桥，同样应随 GUI 会话清理。
        "simulation_obstacles.py",  # 仅仿真域的合成扫描，退出时回收遗留节点。
    }

    def __init__(self, event_log: EventLog | None = None) -> None:
        """创建线程安全的进程表和实时日志出口，文件按进程启动时打开。"""
        self._lock = threading.RLock()
        self._managed: dict[str, ManagedProcess] = {}
        self._events = event_log or EventLog()

    @property
    def event_log(self) -> EventLog:
        """返回受管进程输出所使用的结构化日志总线。"""
        return self._events

    @property
    def log_directory(self) -> Path:
        """返回所有外部进程日志目录。"""
        return LOG_DIRECTORY

    def start(
        self,
        name: str,
        command: Iterable[str],
        *,
        cwd: Path = PROJECT_ROOT,
        setup_files: Iterable[Path] = (),
        extra_environment: dict[str, str] | None = None,
        keep_stdin_open: bool = False,
    ) -> ManagedProcess:
        """在独立会话启动命令，使整个后代进程组可被可靠终止。"""
        argv = tuple(str(part) for part in command)
        if not argv:
            raise ValueError("启动命令不能为空")
        working_directory = Path(cwd).expanduser().resolve()
        if not working_directory.is_dir():
            raise FileNotFoundError(f"工作目录不存在: {working_directory}")

        with self._lock:
            existing = self._managed.get(name)
            if existing is not None and existing.running:
                raise RuntimeError(f"进程 {name} 已在运行 (PID={existing.process.pid})")
            if existing is not None:
                if not self._close_record(existing):
                    raise RuntimeError(
                        f"进程 {name} 的旧日志线程仍未退出，拒绝覆盖记录"
                    )
                self._managed.pop(name, None)

            environment = build_sourced_environment(setup_files)
            if extra_environment:
                environment.update(extra_environment)
            # 跨进程组的仿真进程也要保留原工作区和管理者，不清理另一实例的活动子进程。
            environment["ROS2_ARDUPILOT_STACK"] = f"ground:{PROJECT_ROOT}"
            environment["ROS2_ARDUPILOT_SUPERVISOR"] = str(os.getpid())
            log_path = LOG_DIRECTORY / f"{name}.log"
            log_stream = None
            try:
                LOG_DIRECTORY.mkdir(parents=True, exist_ok=True)
                log_stream = log_path.open("a", encoding="utf-8", buffering=1)
                started_at = datetime.now().isoformat(timespec="seconds")
                log_stream.write(f"\n--- {name} started {started_at} ---\n")
                log_stream.write("command: " + " ".join(argv) + "\n")
            except (OSError, ValueError) as exc:
                self._close_log(name, log_path, log_stream, exc)
                log_stream = None
            self._events.info(name, f"启动进程：{' '.join(argv)}")
            try:
                process = subprocess.Popen(
                    argv,
                    cwd=working_directory,
                    env=environment,
                    # sim_vehicle.py 启动的 MAVProxy 把 EOF 视为退出命令；该流程
                    # 使用保持打开的管道复刻原终端输入，其余后台节点仍用 DEVNULL。
                    stdin=subprocess.PIPE if keep_stdin_open else subprocess.DEVNULL,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                    text=True,
                    encoding="utf-8",
                    errors="surrogateescape",
                    bufsize=1,
                )
            except Exception as exc:
                self._close_log(name, log_path, log_stream)
                self._events.error(name, f"进程启动失败：{exc}")
                raise
            record = ManagedProcess(
                name,
                process,
                argv,
                log_path,
                log_stream,
                process_group_id=os.getpgid(process.pid),
            )
            record.output_thread = threading.Thread(
                target=self._capture_output,
                args=(record,),
                name=f"ground-station-{name}-log",
                daemon=True,
            )
            record.output_thread.start()
            self._managed[name] = record
            return record

    def run_checked(
        self,
        command: Iterable[str],
        *,
        setup_files: Iterable[Path] = (),
        timeout: float = 10.0,
    ) -> subprocess.CompletedProcess[str]:
        """在相同 source 环境中执行短命令，用于初始化前依赖检查。"""
        argv = tuple(str(part) for part in command)
        self._events.debug("preflight", f"执行检查：{' '.join(argv)}")
        result = subprocess.run(
            argv,
            cwd=PROJECT_ROOT,
            env=build_sourced_environment(setup_files),
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=timeout,
            check=False,
        )
        if result.returncode != 0:
            detail = result.stdout.strip() or "无输出"
            self._events.error(
                "preflight", f"检查失败 (code={result.returncode})：{detail}"
            )
        return result

    def get(self, name: str) -> ManagedProcess | None:
        """返回指定受管进程记录。"""
        with self._lock:
            return self._managed.get(name)

    def terminate(self, name: str) -> None:
        """只结束指定受管进程组及其后代，保留其他会话且不扫描历史进程。"""
        with self._lock:
            record = self._managed.get(name)
        if record is None:
            return
        errors: list[str] = []
        self._terminate_managed((record,), errors)
        if errors:
            raise RuntimeError("；".join(errors))
        record.process.wait(timeout=0.1)
        if not self._close_record(record):
            raise RuntimeError(f"{name}: 日志线程尚未退出")
        with self._lock:
            if self._managed.get(name) is record:
                self._managed.pop(name)
        self._events.info("process", f"已停止受管进程组 {name}，其余会话保持")

    def terminate_all(self) -> CleanupReport:
        """分三阶段结束受管进程及历史残留，并在返回前再次扫描验证。"""
        self._events.info("process", "开始清理本项目本地仿真与 RViz 预览进程")
        errors: list[str] = []
        with self._lock:
            records = tuple(self._managed.values())

        self._terminate_managed(records, errors)

        managed_stopped = 0
        with self._lock:
            for record in records:
                name = record.name
                if self._managed.get(name) is not record:
                    continue
                try:
                    record.process.wait(timeout=0.1)
                except subprocess.TimeoutExpired:
                    errors.append(f"{name}: PID {record.process.pid} 无法结束")
                else:
                    managed_stopped += 1
                if not self._close_record(record):
                    errors.append(
                        f"{name}: 日志读取线程未在时限内退出；已跳过阻塞式流关闭"
                    )
                self._managed.pop(name, None)

        stale_pids = tuple(pid for pid, _ in self.find_related_processes())
        self._terminate_pids(stale_pids, errors)

        remaining = tuple(self.find_related_processes())
        report = CleanupReport(
            managed_stopped=managed_stopped,
            stale_stopped=stale_pids,
            remaining=remaining,
            errors=tuple(errors),
        )
        if report.success:
            self._events.info(
                "process",
                f"清理完成：受管进程 {managed_stopped}，历史残留 {len(stale_pids)}",
            )
        else:
            self._events.error(
                "process",
                f"清理不完整：残留={report.remaining}，错误={report.errors}",
            )
        return report

    def _close_log(
        self, name: str, path: Path, stream: TextIO | None, error: Exception | None = None
    ) -> None:
        """关闭时也可能因写满而失败；同一次落盘故障只提示首个原因。"""
        if stream is not None:
            try:
                stream.close()
            except (OSError, ValueError) as exc:
                error = error or exc
        if error is not None:
            self._events.warn(name, f"进程日志落盘失败 {path}：{error}。本次仅保留实时日志")

    def _capture_output(self, record: ManagedProcess) -> None:
        """持续排空子进程管道；文件写入失败时保留实时日志，避免反压阻塞子进程。"""
        if record.process.stdout is None:
            return
        warned_decode = False
        try:
            for raw_line in record.process.stdout:
                if not raw_line.isascii():
                    raw_line, replaced = _INVALID_UTF8_BYTES.subn("\ufffd", raw_line)
                    if replaced and not warned_decode:
                        self._events.warn(record.name, "进程输出含无效 UTF-8 字节，已替换并继续读取")
                        warned_decode = True
                if record.log_stream is not None:
                    try:
                        record.log_stream.write(raw_line)
                    except (OSError, ValueError) as exc:
                        self._close_log(record.name, record.log_path, record.log_stream, exc)
                        record.log_stream = None
                line = raw_line.rstrip("\r\n")
                if line:
                    level = self._explicit_output_level(line, record.name)
                    self._events.emit(level, record.name, line)
        except (OSError, ValueError) as exc:
            if record.running:
                self._events.warn(record.name, f"读取进程日志中断：{exc}")

    # SITL/MAVROS 启动期大量例行输出；降为 DEBUG 以免淹没操作事件。
    _VERBOSE_OUTPUT_MARKERS = (
        "embedding file",
        "loaded default parameter file",
        "validate_structures:",
        "included file",
        "param file",
        "using defaults from",
        "home location",
        "bind port",
        "waiting for heartbeat",
        "fcu url:",
        "gcs bridge",
        "plugin loaded",
        "plugin package:",
        "built-in base_node on",
        "built-in static_transform_publisher",
        "udpreclisten",
        "serial1:",
        "serial2:",
        "serial3:",
        "serial4:",
        "log directory:",
        "frame_id set to",
        "time offset",
        "imu: high resolution",
        "imu: setup",
        "gps: store",
        "gp_origin",
        "version: capabilities",
        "command: ",
        "mode: set mode",
        "component_manager",
        "subscription connected",
        "publisher connected",
        "service response",
        "discovered namespace",
    )

    # 这些源在启动和稳态时都会刷屏，默认只保留 WARN/ERROR 为更高可见等级。
    _CHATTY_SOURCES = frozenset(
        {
            "sitl",
            "mavros",
            "mavros_sim",
            "mavproxy",
            "onboard",
            "rviz",
            "rviz_hardware_preview",
            "guided_sim",
            "simulation_avoidance",
        }
    )

    @classmethod
    def _explicit_output_level(cls, line: str, source: str = "") -> LogLevel:
        """映射子进程输出等级；显式 WARN/ERROR 优先，启动噪音降为 DEBUG。"""
        normalized = line.upper()
        if any(marker in normalized for marker in ("[FATAL]", "[ERROR]")):
            return LogLevel.ERROR
        if any(marker in normalized for marker in ("[WARN]", "[WARNING]")):
            return LogLevel.WARN
        if "[DEBUG]" in normalized:
            return LogLevel.DEBUG
        lowered = line.casefold()
        if any(marker in lowered for marker in cls._VERBOSE_OUTPUT_MARKERS):
            return LogLevel.DEBUG
        # ROS 形如 [INFO] [stamp] [node]: msg 的常规启动信息，对 chatty 源降级。
        if source.casefold() in cls._CHATTY_SOURCES and (
            "[info]" in lowered or "[info " in lowered
        ):
            return LogLevel.DEBUG
        if source.casefold() in cls._CHATTY_SOURCES and cls._looks_like_startup_noise(
            lowered
        ):
            return LogLevel.DEBUG
        return LogLevel.INFO

    @staticmethod
    def _looks_like_startup_noise(lowered_line: str) -> bool:
        """识别无等级标记但仍属启动刷屏的 SITL/MAVROS 行。"""
        noise_prefixes = (
            "embedding ",
            "loaded ",
            "loading ",
            "init ",
            "initialis",
            "initializ",
            "starting ",
            "started ",
            "created ",
            "create ",
            "setup ",
            "config ",
            "configure ",
            "add_server",
            "advertise",
            "subscribed",
            "publishing",
            "published",
            "register",
            "waiting ",
            "connecting ",
            "connected ",
            "detected ",
            "using ",
            "found ",
            "open ",
            "opened ",
            "bind ",
            "listen ",
            "calibrat",
            "ekf3 ",
            "ekf2 ",
            "ahrs:",
            "rcout:",
            "ins:",
            "baro:",
            "compass:",
            "arsp:",
            "flow:",
            "rangefinder:",
            "battery:",
            "scheduler:",
        )
        stripped = lowered_line.lstrip()
        return any(stripped.startswith(prefix) for prefix in noise_prefixes)

    @classmethod
    def find_related_processes(cls) -> list[tuple[int, str]]:
        """扫描外部 ROS/SITL 进程；排除地面站自身及其祖先进程。"""
        excluded = cls._ancestor_pids(os.getpid())
        excluded.add(os.getpid())
        matches: list[tuple[int, str]] = []
        proc_root = Path("/proc")
        for entry in proc_root.iterdir():
            if not entry.name.isdigit():
                continue
            pid = int(entry.name)
            if pid in excluded:
                continue
            try:
                raw = (entry / "cmdline").read_bytes()
            except (FileNotFoundError, PermissionError, ProcessLookupError):
                continue
            argv = [
                token.decode("utf-8", errors="replace")
                for token in raw.split(b"\0")
                if token
            ]
            if not cls._is_related_argv(argv) or not cls._owns_residual(entry):
                continue
            matches.append((pid, " ".join(argv)))
        return sorted(matches)

    @staticmethod
    def _invocation(argv: list[str]) -> list[str]:
        """识别 Python 脚本入口，不从编辑器或诊断程序的文件参数猜测进程。"""
        if argv and re.fullmatch(r"python(?:3(?:\.\d+)?)?", Path(argv[0]).name):
            return argv[1:]
        return argv

    @classmethod
    def _owns_residual(cls, entry: Path) -> bool:
        """只接受本实例的后代，或同一启动壳下已退出 GUI 的遗留进程。"""
        try:
            fields = (entry / "environ").read_bytes().split(b"\0")
            environment = dict(field.split(b"=", 1) for field in fields if b"=" in field)
            if environment.get(b"ROS2_ARDUPILOT_STACK") != os.fsencode(f"ground:{PROJECT_ROOT}"):
                return False
            # 另一工作流可以同时在同一工作区和域 231 的私有命名空间内运行。
            launch = os.environb.get(b"ROS2_ARDUPILOT_LAUNCH_ID")
            if environment.get(b"ROS2_ARDUPILOT_LAUNCH_ID") != launch:
                return False
            owner = environment.get(b"ROS2_ARDUPILOT_SUPERVISOR", b"")
            if not owner.isdigit():
                return False
            pid = int(owner)
            return pid == os.getpid() or (bool(launch) and not cls._pid_alive(pid))
        except (OSError, ValueError):
            return False

    @classmethod
    def _is_related_argv(cls, argv: list[str]) -> bool:
        """仅按实际命令位置识别项目进程，归属由残留扫描另行核实。"""
        argv = cls._invocation(argv)
        if not argv:
            return False
        executable = Path(argv[0]).name
        command_line = " ".join(argv)
        if executable in cls._PROJECT_EXECUTABLES:
            return True

        if executable == "sim_vehicle.py" and "GUID_OPTIONS=8" in argv:
            return True
        if executable in {"MAVProxy.py", "mavproxy.py"}:
            return "127.0.0.1:5762" in command_line
        if executable == "mavros_node":
            return "fcu_url:=tcp://127.0.0.1:5762" in argv
        if executable in {"rviz2", "robot_state_publisher"}:
            return any(
                marker in command_line
                for marker in (
                    "guided_sim",
                    "quadcopter.rviz",
                    "ground_station_preview_robot_state_publisher",
                    "ground_station_waypoint_preview_rviz",
                )
            )
        if executable == "arducopter":
            has_temporary_defaults = any(
                token.startswith("/tmp/tmp") for token in argv
            )
            return (
                "--sim-address=127.0.0.1" in command_line
                and "-I0" in argv
                and has_temporary_defaults
            )

        # 只识别本项目独有的包；通用 MAVROS 还必须匹配本地 SITL 端点。
        if executable == "ros2" and len(argv) >= 4 and argv[1] in {"launch", "run"}:
            return argv[2] in {"guided_sim", "onboard_control"} or (
                argv[2] == "mavros" and "fcu_url:=tcp://127.0.0.1:5762" in argv
            )
        return False

    @staticmethod
    def _ancestor_pids(pid: int) -> set[int]:
        """读取 /proc/status 构造祖先 PID 集合，防止清理命令杀死调用终端。"""
        ancestors: set[int] = set()
        current = pid
        while current > 1:
            try:
                status = Path(f"/proc/{current}/status").read_text(
                    encoding="utf-8", errors="replace"
                )
            except (FileNotFoundError, PermissionError):
                break
            parent = 0
            for line in status.splitlines():
                if line.startswith("PPid:"):
                    parent = int(line.split()[1])
                    break
            if parent <= 1 or parent in ancestors:
                break
            ancestors.add(parent)
            current = parent
        return ancestors

    @classmethod
    def _terminate_managed(
        cls, records: tuple[ManagedProcess, ...], errors: list[str]
    ) -> None:
        """保存仍属本次启动的后代，逐级停止时复核进程组和跨会话后代身份。"""
        groups = {record.process_group_id for record in records}
        # 已 wait 的旧 PID 随时可能被重用。只从活着的组长追踪另开 session 的后代。
        roots = {record.process.pid for record in records if record.running}
        pids = {pid: birth for pid in cls._with_descendants(roots) if (birth := cls._pid_birth(pid))}

        def active() -> bool:
            return any(cls._pid_birth(pid) == birth for pid, birth in pids.items()) or any(
                cls._group_alive(group) for group in groups
            )

        for signum, grace in (
            (signal.SIGINT, 2.0), (signal.SIGTERM, 2.0), (signal.SIGKILL, 1.0),
        ):
            if not active():
                return
            cls._signal_targets(groups, pids, signum, errors)
            deadline = time.monotonic() + grace
            while time.monotonic() < deadline and active():
                time.sleep(0.05)
        if active():
            errors.append(f"进程组 {sorted(groups)} 仍有活动后代")

    @classmethod
    def _signal_targets(
        cls,
        groups: set[int],
        pids: dict[int, str],
        signum: signal.Signals,
        errors: list[str],
    ) -> None:
        """向保存的 PGID 及逃逸到其他 session 的后代发送同一级信号。"""
        signalled = set()
        for group in sorted(groups):
            if not cls._group_alive(group):
                continue
            try:
                os.killpg(group, signum)
                signalled.add(group)
            except ProcessLookupError:
                pass
            except OSError as exc:
                errors.append(f"PGID {group}: {exc}")

        for pid, birth in sorted(pids.items()):
            if cls._pid_birth(pid) != birth:
                continue
            try:
                if os.getpgid(pid) in signalled:
                    continue
                os.kill(pid, signum)
            except ProcessLookupError:
                pass
            except OSError as exc:
                errors.append(f"PID {pid}: {exc}")

    @classmethod
    def _group_alive(cls, group: int) -> bool:
        """只有仍存在带本次管理标记的活动成员，才能继续向原进程组发信号。"""
        for entry in Path("/proc").iterdir():
            if not entry.name.isdigit():
                continue
            try:
                raw = (entry / "stat").read_text(
                    encoding="utf-8", errors="replace"
                )
                fields = raw.rsplit(")", 1)[1].split()
                state = fields[0]
                process_group = int(fields[2])
            except (OSError, IndexError, ValueError):
                continue
            if process_group == group and state not in ("Z", "X") and cls._owns_residual(entry):
                return True
        return False

    @classmethod
    def _terminate_pids(cls, pids: Iterable[int], errors: list[str]) -> None:
        """先 TERM 后 KILL 清理未被当前实例跟踪的历史残留 PID。"""
        pending = {
            pid: birth for pid in cls._with_descendants(set(pids))
            if (birth := cls._pid_birth(pid)) and cls._owns_residual(Path(f"/proc/{pid}"))
        }
        for signum, grace in ((signal.SIGTERM, 1.0), (signal.SIGKILL, 0.5)):
            for pid, birth in tuple(pending.items()):
                if cls._pid_birth(pid) != birth:
                    del pending[pid]
                    continue
                try:
                    os.kill(pid, signum)
                except ProcessLookupError:
                    del pending[pid]
                except OSError as exc:
                    errors.append(f"PID {pid}: {exc}")
                    del pending[pid]
            deadline = time.monotonic() + grace
            while pending and time.monotonic() < deadline:
                pending = {pid: birth for pid, birth in pending.items() if cls._pid_birth(pid) == birth}
                time.sleep(0.05)
        for pid in sorted(pending):
            errors.append(f"PID {pid}: SIGKILL 后仍存活")

    @classmethod
    def _with_descendants(cls, roots: set[int]) -> set[int]:
        """展开残留进程的全部后代，防止 launch 父进程退出后留下未知子进程。"""
        if not roots:
            return set()
        parent_map: dict[int, int] = {}
        for entry in Path("/proc").iterdir():
            if not entry.name.isdigit():
                continue
            try:
                status = (entry / "status").read_text(
                    encoding="utf-8", errors="replace"
                )
            except (FileNotFoundError, PermissionError, ProcessLookupError):
                continue
            for line in status.splitlines():
                if line.startswith("PPid:"):
                    parent_map[int(entry.name)] = int(line.split()[1])
                    break

        expanded = set(roots)
        changed = True
        while changed:
            changed = False
            for pid, parent in parent_map.items():
                if parent in expanded and pid not in expanded:
                    expanded.add(pid)
                    changed = True
        expanded.discard(os.getpid())
        return expanded

    @staticmethod
    def _pid_birth(pid: int) -> str | None:
        """读取非僵尸进程的启动时钟，编号相同但时钟变化的进程不再属于清理目标。"""
        try:
            raw = Path(f"/proc/{pid}/stat").read_text(
                encoding="utf-8", errors="replace"
            )
            fields = raw.rsplit(")", 1)[1].split()
            # /proc/PID/stat 第 22 项，进程名之后从第 3 项状态开始。
            return fields[19] if fields[0] not in ("Z", "X") else None
        except (OSError, IndexError):
            return None

    @classmethod
    def _pid_alive(cls, pid: int) -> bool:
        """判断 PID 是否仍有活动进程。"""
        return cls._pid_birth(pid) is not None

    def _close_record(self, record: ManagedProcess) -> bool:
        """有界关闭日志；读取线程未退时绝不跨线程关闭其缓冲流。"""
        if record.process.stdin is not None:
            try:
                record.process.stdin.close()
            except OSError:
                pass
        if (
            record.output_thread is not None
            and record.output_thread is not threading.current_thread()
        ):
            record.output_thread.join(timeout=1.0)
        if (
            record.output_thread is not None
            and record.output_thread.is_alive()
            and record.output_thread is not threading.current_thread()
        ):
            # TextIOWrapper 正在另一线程执行阻塞 read 时，close() 会永久等待
            # buffered lock。保留 daemon 线程/流交给进程退出回收，先保证 GUI 可退出。
            return False
        try:
            if record.process.stdout is not None:
                record.process.stdout.close()
        except OSError:
            pass
        self._close_log(record.name, record.log_path, record.log_stream)
        return True
