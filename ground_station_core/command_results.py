"""机载命令的服务回执轮询、结果增量与按票等待。"""

from __future__ import annotations

import threading
import time
from collections import Counter, OrderedDict, deque
from collections.abc import Callable

from .config import AVOIDANCE_BACKEND_SWITCH_TIMEOUT_SECONDS
from .event_log import EventLog
from .models import CommandRequest, CommandResult

# 服务 Future 属于当前 ROS context，不能与跨 context 的执行结果一起保留。
PendingServices = dict[int, tuple[object, CommandRequest, float]]

# 这两个请求没有配套的命令结果话题，服务受理后由各自的状态回读核对。
_SERVICE_ONLY = frozenset({"navigation_mode", "avoidance_backend"})

# 增量窗口保持原容量，结束的运动票和离散命令分别保留一窗供缺口对账。
_RESULT_WINDOW = 512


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
        done = future.done()
        if not done and now < deadline:
            continue
        pending_services.pop(ticket)
        unknown = "等待机载服务接收确认超时"
        if done:
            try:
                response = future.result()
            except Exception as exc:
                unknown = f"机载服务调用异常: {exc}"
            else:
                if response is not None:
                    accepted = bool(response.success if command.name == "avoidance_backend" else response.accepted)
                    if not accepted or command.name in _SERVICE_ONLY:
                        emit_result(ticket, command.name, accepted, response.message, final=True)
                    continue
                unknown = "机载服务无响应"
        # 传输层失去回执不代表机载拒绝。保留原票，等待可靠结果，不重发。
        emit_result(ticket, command.name, False, f"{unknown}，结果未知", final=False)


class CommandResults:
    """客户端内共享一个结果游标，增量窗口与按票查询受同一把条件锁保护。"""

    def __init__(self, events: EventLog) -> None:
        """结果索引跨连接保留，只有当前连接发出的命令才允许接收话题。"""
        self._events = events
        self._condition = threading.Condition()
        self._sequence = 0
        self._results: deque[CommandResult] = deque(maxlen=_RESULT_WINDOW)
        self._ticket_results: dict[int, CommandResult] = {}
        self._submitted: dict[int, tuple[str, str]] = {}
        self._waiters: Counter[int] = Counter()
        self._motion_history: OrderedDict[int, None] = OrderedDict()
        self._discrete_history: OrderedDict[int, None] = OrderedDict()

    def submitted(self, command: CommandRequest, source_id: str) -> None:
        """在实际发送边界登记来源和命令，等待 Tag 或仍排队的票不接收回执。"""
        with self._condition:
            self._submitted[command.ticket] = (source_id, command.name)

    def disconnect(self) -> None:
        """ROS 会话串行更替，旧连接的未决票不再接收下一连接的回执。"""
        with self._condition:
            for ticket in self._submitted:
                if result := self._ticket_results.get(ticket):
                    self._archive(result)
            self._submitted.clear()

    def _archive(self, result: CommandResult) -> None:
        """在条件锁内回收结束或已断开的票。等待线程尚未取走的结果延后回收。"""
        history = self._motion_history if result.command == "motion" else self._discrete_history
        history[result.ticket] = None
        history.move_to_end(result.ticket)
        if len(history) > _RESULT_WINDOW:
            ticket, _ = history.popitem(last=False)
            if ticket not in self._waiters:
                self._ticket_results.pop(ticket, None)

    def service_result(self, ticket: int, command: str, success: bool, message: str, *, final: bool) -> None:
        """话题已终结或连接已退出时，迟来的服务信息不可改写结论。"""
        with self._condition:
            active = self._submitted.get(ticket)
            if active is None or active[1] != command:
                return
            self.record(ticket, command, success, message, final)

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
            self._waiters[ticket] += 1
            try:
                while True:
                    result = self._ticket_results.get(ticket)
                    if result is not None and (result.final or not require_final):
                        return result
                    remaining = deadline - time.monotonic()
                    if remaining <= 0.0:
                        return None
                    self._condition.wait(timeout=remaining)
            finally:
                self._waiters[ticket] -= 1
                if not self._waiters[ticket]:
                    del self._waiters[ticket]
                    if (ticket not in self._submitted and ticket not in self._motion_history
                            and ticket not in self._discrete_history):
                        self._ticket_results.pop(ticket, None)

    def ingest(self, message: object, successful: bool) -> None:
        """只合并本连接、同来源、同命令的可靠结果，保留航点计数。"""
        ticket = int(getattr(message, "sequence", 0))
        command = str(getattr(message, "command", ""))
        source_id = str(getattr(message, "source_id", ""))
        with self._condition:
            if command in _SERVICE_ONLY or self._submitted.get(ticket) != (source_id, command):
                return
            self.record(
                ticket, command, successful,
                str(getattr(message, "message", "")),
                bool(getattr(message, "final", True)),
                int(getattr(message, "waypoint_index", 0)),
                int(getattr(message, "waypoint_count", 0)),
                source_id,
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
            previous = self._ticket_results.get(ticket)
            if previous and (previous.final or previous.command != command):
                return
            if previous and previous.success and not success and not final:
                # 服务确认晚于机载进度，不能让本地超时覆盖已有执行证据。
                self._events.warn("command", f"{command} (ticket={ticket}) 已有机载进度，继续等终态")
                return
            if final or command in _SERVICE_ONLY:
                self._submitted.pop(ticket, None)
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
            if ticket not in self._submitted:
                self._archive(result)
            self._condition.notify_all()
        detail = f"{command} (ticket={ticket})：{message}"
        if not success and not final:
            self._events.warn("command", detail)
        elif not success:
            self._events.error("command", detail)
        elif final or command != "motion":
            self._events.info("command", detail)
        else:
            self._events.debug("command", detail)
