"""机载命令的服务回执轮询、结果增量与按票等待。"""

from __future__ import annotations

import threading
import time
from collections import Counter, deque
from collections.abc import Callable

from .config import AVOIDANCE_BACKEND_SWITCH_TIMEOUT_SECONDS
from .event_log import EventLog
from .models import CommandRequest, CommandResult

# 服务 Future 只属于本连接。截止时间为 None 表示已提示过超时，仍等真实响应。
PendingServices = dict[int, tuple[object, CommandRequest, float | None]]

# 这两个请求没有配套的命令结果话题，服务受理后由各自的状态回读核对。
_SERVICE_ONLY = frozenset({"navigation_mode", "avoidance_backend"})

# 与机载结果发送上限和两端 DDS 历史一致。未读终态按票补查，不用加大增量窗口。
RESULT_WINDOW = 512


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
    """先处理已到回执，超时只提示一次。机载未受理的请求可能只有服务拒绝。"""
    now = time.monotonic()
    for ticket, (future, command, deadline) in tuple(pending_services.items()):
        if not future.done():
            if deadline is not None and now >= deadline:
                pending_services[ticket] = (future, command, None)
                emit_result(ticket, command.name, False, "等待机载服务接收确认超时，结果未知", final=False)
            continue
        pending_services.pop(ticket)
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
        if deadline is not None:
            emit_result(ticket, command.name, False, f"{unknown}，结果未知", final=False)


class CommandResults:
    """客户端内共享一个结果游标，增量窗口与按票查询受同一把条件锁保护。"""

    def __init__(self, events: EventLog) -> None:
        """结果索引跨连接保留，只有当前连接发出的命令才允许接收话题。"""
        self._events = events
        self._condition = threading.Condition()
        self._sequence = 0
        self._results: deque[CommandResult] = deque(maxlen=RESULT_WINDOW)
        self._ticket_results: dict[int, CommandResult] = {}
        self._submitted: dict[int, tuple[str, str, int]] = {}
        self._waiters: Counter[int] = Counter()
        self._latest_ticket: dict[str, int] = {}
        self._read_through: int | None = None
        self._unread: dict[int, int] = {}

    def keep_until_read(self) -> None:
        """仅隔离链两端各自的单一游标使用。普通 ROS 客户端可能没有增量读者。"""
        with self._condition:
            if self._read_through is None:
                self._read_through = self._sequence

    def submitted(self, command: CommandRequest, source_id: str) -> None:
        """在实际发送边界登记来源和命令，等待 Tag 或仍排队的票不接收回执。"""
        with self._condition:
            self._submitted[command.ticket] = (source_id, command.name, command.lease_generation)

    def disconnect(self) -> None:
        """ROS 会话串行更替，旧连接的未决票不再接收下一连接的回执。"""
        with self._condition:
            retired = self._submitted
            self._submitted = {}
            for ticket in retired:
                self._release_if_unused(ticket)

    def _release_if_unused(self, ticket: int) -> None:
        """在条件锁内回收窗口外的旧票，等待线程取走后再释放其结果。"""
        result = self._ticket_results.get(ticket)
        if (result is not None and result.sequence <= self._sequence - RESULT_WINDOW
                and ticket not in self._submitted and ticket not in self._waiters
                and ticket != self._latest_ticket.get(result.command)):
            # 一次接管可撤销超过整个窗口的请求，先让读者按未决票补查终态。
            if result.final and self._read_through is not None and result.sequence > self._read_through:
                self._unread[ticket] = result.sequence
                return
            del self._ticket_results[ticket]

    def service_result(self, ticket: int, command: str, success: bool, message: str, *, final: bool) -> None:
        """话题已终结或连接已退出时，迟来的服务信息不可改写结论。"""
        with self._condition:
            active = self._submitted.get(ticket)
            if active is None or active[1] != command:
                return
            self.record(ticket, command, success, message, final)

    def poll_services(self, pending_services: PendingServices) -> None:
        """可靠终态先到则清退服务。没有结果话题的请求只在等待服务期间占用在途登记。"""
        if not pending_services:
            return
        service_only = []
        with self._condition:
            for ticket, (_, command, _) in tuple(pending_services.items()):
                if ticket not in self._submitted:
                    pending_services.pop(ticket)
                elif command.name in _SERVICE_ONLY:
                    service_only.append(ticket)
        poll_services(pending_services, self.service_result)
        for ticket in service_only:
            if ticket not in pending_services:
                # 服务已异常结束或返回空值时，保留未知，但已没有后续回执通道。
                with self._condition:
                    self._submitted.pop(ticket, None)
                    self._release_if_unused(ticket)

    def results_after(self, sequence: int) -> list[CommandResult]:
        """返回指定本地结果序号之后的增量事件。"""
        with self._condition:
            # 传入的游标表示上次已经消费的位置，本次返回的增量仍可能需要补查。
            if self._read_through is not None and sequence > self._read_through:
                self._read_through = min(sequence, self._sequence)
                for ticket, index in tuple(self._unread.items()):
                    if index <= self._read_through:
                        del self._unread[ticket]
                        self._release_if_unused(ticket)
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
                    self._release_if_unused(ticket)

    def ingest(self, message: object, successful: bool) -> None:
        """只合并本连接、同来源、同持权期、同命令的可靠结果，保留航点计数。"""
        ticket = int(getattr(message, "sequence", 0))
        command = str(getattr(message, "command", ""))
        source_id = str(getattr(message, "source_id", ""))
        generation = int(getattr(message, "lease_generation", 0))
        if not generation:
            return
        with self._condition:
            if command in _SERVICE_ONLY or self._submitted.get(ticket) != (source_id, command, generation):
                return
            self.record(
                ticket, command, successful,
                str(getattr(message, "message", "")),
                bool(getattr(message, "final", True)),
                int(getattr(message, "waypoint_index", 0)),
                int(getattr(message, "waypoint_count", 0)),
                source_id,
                generation,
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
        lease_generation: int = 0,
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
            if final:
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
                lease_generation,
            )
            evicted = self._results[0] if len(self._results) == RESULT_WINDOW else None
            self._results.append(result)
            self._ticket_results[ticket] = result
            # 界面每类操作只追踪最新一票。旧 LAND 迟到也不能替换已重发的高票号。
            latest = self._latest_ticket.get(command)
            if latest is None or ticket > latest:
                self._latest_ticket[command] = ticket
                if latest is not None:
                    self._release_if_unused(latest)
            if evicted is not None:
                self._release_if_unused(evicted.ticket)
            self._condition.notify_all()
        detail = f"{command} (ticket={ticket})：{message}"
        if not success and not final:
            self._events.warn("command", detail)
        elif not success:
            self._events.error("command", detail)
        elif command != "stick" and (final or command != "motion"):
            self._events.info("command", detail)
        else:
            self._events.debug("command", detail)
