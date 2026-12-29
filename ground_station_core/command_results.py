"""机载命令的服务回执轮询、结果增量与按票等待。"""

from __future__ import annotations

import threading
import time
from collections import deque
from collections.abc import Callable

from .config import AVOIDANCE_BACKEND_SWITCH_TIMEOUT_SECONDS
from .event_log import EventLog
from .models import CommandRequest, CommandResult

# 服务 Future 属于当前 ROS context，不能与跨 context 的执行结果一起保留。
PendingServices = dict[int, tuple[object, CommandRequest, float]]


def reconcile_gap(
    cursor: int, events: list[CommandResult], pending_tickets: tuple[int, ...],
    lookup: Callable[..., CommandResult | None] | None,
) -> tuple[range, list[CommandResult]]:
    """显式返回缺失区间，仅补查当前未决票。没有索引的离线客户端保留未知。"""
    gap = range(cursor + 1, events[0].sequence) if events else range(0)
    if not gap or lookup is None:
        return gap, events
    recovered = []
    for ticket in pending_tickets:
        result = lookup(ticket, timeout=0, require_final=False)
        # 查询期间仍可能收到更新，窗口之后的新结果留给下一次增量读取。
        if result is not None and result.ticket == ticket and result.sequence in gap:
            recovered.append(result)
    recovered.sort(key=lambda result: result.sequence)
    return gap, recovered + events


def track_service(pending_services: PendingServices, command: CommandRequest, future) -> None:
    """在异步调用返回后计时，后端切换使用独立的响应时限。"""
    pending_services[command.ticket] = (
        future,
        command,
        time.monotonic() + (
            AVOIDANCE_BACKEND_SWITCH_TIMEOUT_SECONDS
            if command.name == "avoidance_backend" else 6.0
        ),
    )


def poll_services(pending_services: PendingServices, emit_result) -> None:
    """先处理就绪回执，再处理未响应的超时。飞行命令接收后另等机载执行结果。"""
    now = time.monotonic()
    for ticket, (future, command, deadline) in tuple(pending_services.items()):
        if future.done():
            try:
                response = future.result()
                accepted = bool(response and (
                    response.success if command.name == "avoidance_backend" else response.accepted
                ))
                if accepted and command.name in {"navigation_mode", "avoidance_backend"}:
                    emit_result(ticket, command.name, True, response.message, final=True)
                if not accepted:
                    message = response.message if response else "机载服务无响应"
                    emit_result(
                        ticket, command.name, False, message, final=True
                    )
            except Exception as exc:
                emit_result(
                    ticket,
                    command.name,
                    False,
                    f"机载服务调用异常: {exc}",
                    final=True,
                )
            pending_services.pop(ticket, None)
        elif now >= deadline:
            emit_result(
                ticket,
                command.name,
                False,
                "等待机载服务接收确认超时",
                final=True,
            )
            pending_services.pop(ticket, None)


class CommandResults:
    """客户端内共享一个结果游标，增量窗口与按票查询受同一把条件锁保护。"""

    def __init__(self, events: EventLog) -> None:
        self._events = events
        self._condition = threading.Condition()
        self._sequence = 0
        self._results: deque[CommandResult] = deque(maxlen=512)
        self._ticket_results: dict[int, CommandResult] = {}

    def results_after(self, sequence: int) -> list[CommandResult]:
        """返回指定本地结果序号之后的增量事件。"""
        with self._condition:
            return [result for result in self._results if result.sequence > sequence]

    def wait_for_result(
        self, ticket: int, timeout: float, require_final: bool = True
    ) -> CommandResult | None:
        """供初始化流程与 CLI 等待机载命令的终态或进度。"""
        deadline = time.monotonic() + timeout
        with self._condition:
            while True:
                result = self._ticket_results.get(ticket)
                if result is not None and (result.final or not require_final):
                    return result
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return None
                self._condition.wait(timeout=remaining)

    def ingest(self, message: object, successful: bool) -> None:
        """保留机载可靠结果中用于 GUI 终态投影的航点计数。"""
        self.record(
            int(getattr(message, "sequence", 0)),
            str(getattr(message, "command", "")),
            successful,
            str(getattr(message, "message", "")),
            bool(getattr(message, "final", True)),
            int(getattr(message, "waypoint_index", 0)),
            int(getattr(message, "waypoint_count", 0)),
            str(getattr(message, "source_id", "")),
        )

    def record(
        self,
        ticket: int,
        command: str,
        success: bool,
        message: str,
        final: bool = True,
        waypoint_index: int = 0,
        waypoint_count: int = 0,
        source_id: str = "",
    ) -> None:
        """统一保存本地传输错误与远端可靠命令结果。"""
        with self._condition:
            self._sequence += 1
            result = CommandResult(
                self._sequence,
                ticket,
                command,
                success,
                message,
                final,
                waypoint_index,
                waypoint_count,
                source_id,
            )
            self._results.append(result)
            self._ticket_results[ticket] = result
            self._condition.notify_all()
        detail = f"{command} (ticket={ticket})：{message}"
        if not success:
            self._events.error("command", detail)
        elif final or command != "motion":
            self._events.info("command", detail)
        else:
            self._events.debug("command", detail)
