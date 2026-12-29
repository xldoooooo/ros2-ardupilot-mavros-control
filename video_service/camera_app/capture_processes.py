"""摄像头采集链路的进程组、进度读取线程和日志句柄。
调用方串行执行启动和停止。状态锁只保护句柄交接及本轮事件，不跨越进程等待。
"""

from __future__ import annotations

from collections.abc import Callable
from datetime import datetime
import os
from pathlib import Path
import signal
import subprocess
import threading
from typing import TextIO

from .config import RuntimePaths


def _live_pid(process: subprocess.Popen[str] | None) -> int:
    """停机可能恰好解除进程引用，存活检查和 PID 必须来自同一个对象。"""
    return process.pid if process is not None and process.poll() is None else 0


def _terminate(process: subprocess.Popen[str], first: signal.Signals, timeout: float) -> None:
    """只向本服务创建的进程组发信号，沿用各自的首次等待及后续有界升级。"""
    if process.poll() is not None:
        return
    for sig, seconds in ((first, timeout), (signal.SIGTERM, 2.0), (signal.SIGKILL, 1.0)):
        try:
            os.killpg(process.pid, sig)
            process.wait(timeout=seconds)
            return
        except (ProcessLookupError, subprocess.TimeoutExpired):
            pass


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

    def mediamtx_pid(self) -> int:
        with self._lock:
            return _live_pid(self._server)

    def ffmpeg_pid(self) -> int:
        with self._lock:
            return _live_pid(self._writer)

    def owns_writer(self) -> bool:
        """进程退出后仍持有监控和日志，直到原片检查结束。"""
        with self._lock:
            return self._writer is not None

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

    def stop_writer(self, timeout: float) -> None:
        """等待 FFmpeg 结束写入和监控线程收尾，期间保留 RTSP 服务。"""
        with self._lock:
            writer, monitor = self._writer, self._monitor
        if writer is not None:
            _terminate(writer, signal.SIGINT, timeout)
        if monitor is not None and monitor.is_alive():
            monitor.join(timeout=1.0)

    def release(self) -> None:
        """原片检查后再停止 RTSP，成组解除句柄，最后在锁外关闭日志。"""
        with self._lock:
            server = self._server
        if server is not None:
            _terminate(server, signal.SIGTERM, 3.0)
        with self._lock:
            logs = self._writer_log, self._server_log
            self._writer = self._server = None
            self._monitor = None
            self._writer_log = self._server_log = None
        for log in logs:
            if log is not None:
                try:
                    log.close()
                except OSError:
                    pass
