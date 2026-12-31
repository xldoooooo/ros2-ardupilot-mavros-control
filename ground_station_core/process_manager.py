"""仅监督当前实例启动的本地进程组，记录输出并分级终止。"""

from __future__ import annotations

import os
import re
import signal
import subprocess
import threading
import time
from collections.abc import Iterable
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import TextIO
from uuid import uuid4

from .config import PROJECT_ROOT
from .event_log import EventLog, LogLevel

LOG_DIRECTORY = Path("/tmp/ros2_ardupilot_ground_station")
# surrogateescape 仅将无法解码的字节映射到此范围，正常文本中的 � 不会误报。
_INVALID_UTF8_BYTES = re.compile(r"[\udc80-\udcff]")


def _children(pid: int) -> set[int]:
    """子进程可能由任意线程创建，读取各线程的直接子进程。"""
    children = set()
    for path in Path(f"/proc/{pid}/task").glob("*/children"):
        try:
            children.update(map(int, path.read_text().split()))
        except (OSError, ValueError):
            continue
    return children


@dataclass
class ManagedProcess:
    """由地面站启动的独立进程组及其日志句柄。"""

    name: str
    process: subprocess.Popen
    command: tuple[str, ...]
    log_path: Path
    log_stream: TextIO | None
    process_group_id: int
    launch_id: str  # 每次启动独立分配，组长退出后不能只凭可能复用的 PGID 发信号。
    output_thread: threading.Thread | None = None

    @property
    def running(self) -> bool:
        """返回进程组领头进程是否仍在运行。"""
        return self.process.poll() is None

    def has_child_argument(self, argument: str) -> bool:
        """只在该启动器的直接子进程中核对完整参数，不扩大进程清理范围。"""
        expected = os.fsencode(argument)
        for pid in _children(self.process.pid):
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
    errors: tuple[str, ...] = ()

    @property
    def success(self) -> bool:
        """受管进程、租约及会话收尾错误均会使清理失败。"""
        return not self.errors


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
        capture_output=True,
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
    """仅从显式登记的启动记录追踪进程，拒绝按命令或名称认领外部进程。"""

    def __init__(self, event_log: EventLog | None = None) -> None:
        """创建线程安全的进程表和实时日志出口，文件按进程启动时打开。"""
        self._lock = threading.RLock()
        self._managed: dict[str, ManagedProcess] = {}
        self._events = event_log or EventLog()

    @property
    def event_log(self) -> EventLog:
        """返回受管进程输出所使用的结构化日志总线。"""
        return self._events

    def start(
        self,
        name: str,
        command: Iterable[str],
        *,
        cwd: Path = PROJECT_ROOT,
        setup_files: Iterable[Path] = (),
        extra_environment: dict[str, str] | None = None,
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
            # 工作区标记供机载脚本排除地面进程，启动标记只用于本条托管记录。
            environment["ROS2_ARDUPILOT_STACK"] = f"ground:{PROJECT_ROOT}"
            launch_id = uuid4().hex
            environment["ROS2_ARDUPILOT_SUPERVISOR"] = launch_id
            log_path = LOG_DIRECTORY / f"{name}.log"
            log_stream = None
            try:
                LOG_DIRECTORY.mkdir(parents=True, exist_ok=True)
                log_stream = log_path.open("a", encoding="utf-8", buffering=1)
                started_at = datetime.now().astimezone().isoformat(timespec="seconds")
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
                    stdin=subprocess.DEVNULL,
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
                process_group_id=process.pid,  # start_new_session 使该进程成为组长。
                launch_id=launch_id,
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
        """只结束指定受管进程组及其后代，保留其他会话。"""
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
        """仅停止调用时登记的受管进程，失败记录留待重试。"""
        errors: list[str] = []
        with self._lock:
            records = tuple(self._managed.values())
        if not records:
            return CleanupReport()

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
                    continue
                if not self._close_record(record):
                    errors.append(
                        f"{name}: 日志读取线程未在时限内退出；已跳过阻塞式流关闭"
                    )
                    continue
                managed_stopped += 1
                self._managed.pop(name, None)

        report = CleanupReport(managed_stopped=managed_stopped, errors=tuple(errors))
        if report.success:
            self._events.info("process", f"已停止 {managed_stopped} 个受管进程")
        else:
            self._events.error("process", "受管进程清理失败：" + "；".join(errors))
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

    @staticmethod
    def _explicit_output_level(line: str, source: str) -> LogLevel:
        """保留子进程显式日志等级，预览工具的常规输出仅作调试日志。"""
        normalized = line.upper()
        if "[FATAL]" in normalized or "[ERROR]" in normalized:
            return LogLevel.ERROR
        if "[WARN]" in normalized or "[WARNING]" in normalized:
            return LogLevel.WARN
        if "[DEBUG]" in normalized or (source == "rviz" and "[INFO]" in normalized):
            return LogLevel.DEBUG
        return LogLevel.INFO

    @classmethod
    def _terminate_managed(
        cls, records: tuple[ManagedProcess, ...], errors: list[str]
    ) -> None:
        """保存仍属本次启动的后代，逐级停止时复核进程组和跨会话后代身份。"""
        groups = {record.process_group_id: record.launch_id for record in records}
        # 已 wait 的旧 PID 随时可能被重用。只从活着的组长追踪另开 session 的后代。
        roots = {record.process.pid for record in records if record.running}
        pids = {pid: birth for pid in cls._with_descendants(roots) if (birth := cls._pid_birth(pid))}

        def active() -> bool:
            return any(cls._pid_birth(pid) == birth for pid, birth in pids.items()) or any(
                cls._group_alive(group, launch_id) for group, launch_id in groups.items()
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
        groups: dict[int, str],
        pids: dict[int, str],
        signum: signal.Signals,
        errors: list[str],
    ) -> None:
        """向保存的 PGID 及逃逸到其他 session 的后代发送同一级信号。"""
        signalled = set()
        for group, launch_id in groups.items():
            if not cls._group_alive(group, launch_id):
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

    @staticmethod
    def _group_alive(group: int, launch_id: str) -> bool:
        """只有仍存在带本次管理标记的活动成员，才能继续向原进程组发信号。"""
        marker = os.fsencode(f"ROS2_ARDUPILOT_SUPERVISOR={launch_id}")
        for entry in Path("/proc").iterdir():
            if not entry.name.isdigit():
                continue
            try:
                raw = (entry / "stat").read_text(
                    encoding="utf-8", errors="replace"
                )
                fields = raw.rsplit(")", 1)[1].split()
                if int(fields[2]) != group or fields[0] in ("Z", "X"):
                    continue
                if marker in (entry / "environ").read_bytes().split(b"\0"):
                    return True
            except (OSError, IndexError, ValueError):
                continue
        return False

    @staticmethod
    def _with_descendants(roots: set[int]) -> set[int]:
        """只沿受管进程树向下追踪，包含另建 session 的后代。"""
        expanded = set(roots)
        pending = list(roots)
        while pending:
            children = _children(pending.pop()) - expanded
            pending.extend(children)
            expanded.update(children)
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

    def _close_record(self, record: ManagedProcess) -> bool:
        """有界关闭日志；读取线程未退时绝不跨线程关闭其缓冲流。"""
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
