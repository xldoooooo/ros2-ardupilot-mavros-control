"""摄像头采集链路的进程组、进度读取线程和日志句柄。
调用方串行执行启动和停止。状态锁只保护句柄交接及本轮事件，不跨越进程等待。
"""

from __future__ import annotations

from collections.abc import Callable
from datetime import datetime
import logging
import os
from pathlib import Path
import signal
import subprocess
import threading
from typing import TextIO

from .config import RuntimePaths


# 首次信号给 FFmpeg 留出封装时间，RTSP 服务器在原片检查之后单独关闭。
_FFMPEG_STOP_SECONDS = 10.0
_MEDIAMTX_STOP_SECONDS = 3.0


def _live_pid(process: subprocess.Popen[str] | None) -> int:
    """停机可能恰好解除进程引用，存活检查和 PID 必须来自同一个对象。"""
    return process.pid if process is not None and process.poll() is None else 0


def _terminate(process: subprocess.Popen[str], first: signal.Signals, timeout: float) -> bool:
    """只向本服务创建的进程组发信号，等待用尽时不能推断进程已退出。"""
    if process.poll() is not None:
        return True
    for sig, seconds in ((first, timeout), (signal.SIGTERM, 2.0), (signal.SIGKILL, 1.0)):
        try:
            os.killpg(process.pid, sig)
            process.wait(timeout=seconds)
            return True
        except ProcessLookupError:
            # 组已消失，不再对这个数字进程组升级信号。
            return process.poll() is not None
        except subprocess.TimeoutExpired:
            if process.poll() is not None:
                return True
    return False


def _write_log_header(stream: TextIO, component: str) -> None:
    """在追加日志中建立清晰的每次启动边界。"""
    stamp = datetime.now().isoformat(timespec="seconds")
    stream.write(f"\n--- {component} started {stamp} ---\n")


def log_tail(path: Path, limit: int = 8) -> str:
    """只把最近的非空诊断行交给状态查询。"""
    try:
        content = path.read_text(encoding="utf-8", errors="replace")
        lines = [line.strip() for line in content.splitlines() if line.strip()]
    except OSError:
        return "无日志"
    return " | ".join(lines[-limit:]) or "无日志"


class CaptureProcesses:
    """独占本服务的一组采集进程。外部只读 PID，监控回调不传递进程句柄。"""

    def __init__(self, paths: RuntimePaths, state_lock: threading.RLock) -> None:
        self._paths = paths
        self._lock = state_lock
        self._server: subprocess.Popen[str] | None = None
        self._writer: subprocess.Popen[str] | None = None
        self._server_log: TextIO | None = None
        self._writer_log: TextIO | None = None
        self._monitor: threading.Thread | None = None
        self._cleanup_error = ""

    def mediamtx_pid(self) -> int:
        with self._lock:
            return _live_pid(self._server)

    def ffmpeg_pid(self) -> int:
        with self._lock:
            return _live_pid(self._writer)

    @property
    def cleanup_error(self) -> str:
        with self._lock:
            return self._cleanup_error

    def attached(self) -> bool:
        """退出后仍需回收原片、管道或日志，不能只看进程是否存活。"""
        with self._lock:
            return self._writer is not None or self._server is not None

    def restart_blocked(self) -> bool:
        """已超时但随后退出的进程可以在开新轮前正常回收。"""
        with self._lock:
            return bool(self._cleanup_error and (_live_pid(self._writer) or _live_pid(self._server)))

    def start_server(self, binary: Path) -> None:
        """先登记日志，确保写入失败或创建进程失败时仍能统一清理。"""
        log = self._paths.mediamtx_log.open("a", encoding="utf-8", buffering=1)
        with self._lock:
            self._server_log = log
        _write_log_header(log, "MediaMTX")
        server = subprocess.Popen(
            [str(binary), str(self._paths.mediamtx_config)],
            stdin=subprocess.DEVNULL,
            stdout=log,
            stderr=subprocess.STDOUT,
            text=True,
            start_new_session=True,
        )
        with self._lock:
            self._server = server

    def start_writer(
        self,
        build_command: Callable[[], list[str]],
        progress: Callable[[str, str], None],
        exited: Callable[[int], None],
    ) -> None:
        """登记 FFmpeg 后再启动管道读取线程，确保立即退出也归属本轮。"""
        log = self._paths.ffmpeg_log.open("a", encoding="utf-8", buffering=1)
        with self._lock:
            self._writer_log = log
        _write_log_header(log, "FFmpeg")
        command = build_command()
        log.write("command: " + " ".join(command) + "\n")
        writer = subprocess.Popen(
            command,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=log,
            text=True,
            bufsize=1,
            start_new_session=True,
        )
        with self._lock:
            self._writer = writer
        monitor = threading.Thread(
            target=self._read_progress,
            args=(writer, progress, exited),
            name="camera-service-ffmpeg-monitor",
            daemon=True,
        )
        with self._lock:
            self._monitor = monitor
        monitor.start()

    def _read_progress(
        self,
        writer: subprocess.Popen[str],
        progress: Callable[[str, str], None],
        exited: Callable[[int], None],
    ) -> None:
        """旧线程仍需读完管道并等待退出，但不能改写下一轮的进度或故障。"""
        if writer.stdout is not None:
            for line in writer.stdout:
                key, separator, value = line.strip().partition("=")
                if separator and key:
                    with self._lock:
                        if writer is self._writer:
                            progress(key, value)
        code = writer.wait()
        with self._lock:
            if writer is self._writer:
                exited(code)

    def stop(self, finalize_recording: Callable[[], None]) -> bool:
        """先停采集，再核验原片、停 RTSP。未确认退出的进程留待下次关闭重试。"""
        with self._lock:
            writer, monitor, server = self._writer, self._monitor, self._server
        writer_done = writer is None or _terminate(writer, signal.SIGINT, _FFMPEG_STOP_SECONDS)
        if monitor is not None and monitor.is_alive():
            monitor.join(timeout=1.0)
        # 监控线程收尾期间进程可能刚好退出。活跃的 partial 不能校验、改名或结清。
        if writer is not None and not writer_done:
            writer_done = writer.poll() is not None
        if writer_done:
            finalize_recording()
        server_done = server is None or _terminate(server, signal.SIGTERM, _MEDIAMTX_STOP_SECONDS)

        logs = []
        pending = []
        with self._lock:
            if writer_done:
                logs.append(self._writer_log)
                self._writer = self._monitor = self._writer_log = None
            else:
                pending.append("FFmpeg")
            if server_done:
                logs.append(self._server_log)
                self._server = self._server_log = None
            else:
                pending.append("MediaMTX")
            self._cleanup_error = (
                f"{'、'.join(pending)} 退出未确认，暂不能重新启动，请再次关闭摄像头重试"
                if pending else ""
            )
        for log in logs:
            if log is not None:
                try:
                    log.close()
                except OSError:
                    pass
        if pending:
            logging.warning(self._cleanup_error)
        return not pending
