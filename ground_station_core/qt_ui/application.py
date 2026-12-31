"""桌面与 station 命令行共用原窗口的终止信号处理和退出收尾。"""

from __future__ import annotations

import signal
import sys
from collections.abc import Callable
from typing import TYPE_CHECKING

from PySide6.QtCore import QTimer

if TYPE_CHECKING:
    from PySide6.QtWidgets import QApplication

    from .main_window import GroundStationWindow

# 覆盖终端断开、键盘中断、POSIX quit 与常规终止。SIGKILL 无法被捕获。
_TERMINATION_SIGNALS = (
    signal.SIGHUP,
    signal.SIGINT,
    signal.SIGQUIT,
    signal.SIGTERM,
)


def _install_termination_signal_handlers(
    callback: Callable[[str], None],
) -> Callable[[], None]:
    """把终端/进程管理器的可捕获终止信号转交 GUI，并返回恢复函数。"""
    previous_handlers: dict[signal.Signals, object] = {}

    def handle(signum: int, _frame: object) -> None:
        signal_name = signal.Signals(signum).name
        callback(signal_name)

    for signum in _TERMINATION_SIGNALS:
        previous_handlers[signum] = signal.getsignal(signum)
        signal.signal(signum, handle)

    def restore() -> None:
        """恢复进程进入 Qt 事件循环前的信号处理器。"""
        for signum, previous in previous_handlers.items():
            signal.signal(signum, previous)

    return restore


def run_station(application: QApplication, window: GroundStationWindow) -> int:
    """在 Qt 主线程请求安全退出，等后端结算完毕再归还信号处理权。"""
    # Python 信号处理器只写入一个待处理槽；Qt 定时器再从主事件循环发起退出，
    # 避免终端 SIGHUP 直接终止进程并绕过窗口的环境清理线程。
    pending_signal: list[str | None] = [None]

    def remember_signal(signal_name: str) -> None:
        pending_signal[0] = signal_name

    restore_signal_handlers = _install_termination_signal_handlers(remember_signal)
    signal_timer = QTimer()
    signal_timer.setInterval(50)  # 让 Qt 在空闲时也能及时分派 Python 信号。

    def dispatch_signal() -> None:
        signal_name = pending_signal[0]
        if signal_name is None:
            return
        pending_signal[0] = None
        window.request_external_shutdown(signal_name)

    signal_timer.timeout.connect(dispatch_signal)
    try:
        signal_timer.start()
        window.show()
        code = application.exec()
    finally:
        # 应用直接退出或事件循环异常时也要结算本轮回执和归档。
        signal_timer.stop()
        try:
            report = window.finalize_process_exit()
        finally:
            restore_signal_handlers()
    if not report.success:
        print(f"[GS] 退出清理不完整，{'，'.join(report.errors)}", file=sys.stderr, flush=True)
        return code or 1
    return code
