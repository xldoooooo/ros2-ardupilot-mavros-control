"""V5 单会话任务状态。窗口提交事件并读取不可变快照，领域层不持有 UI 或通讯对象。"""

from __future__ import annotations

from dataclasses import dataclass, replace

from ..models import CommandResult


@dataclass(frozen=True)
class CommandState:
    """本地待办按名称互锁，航点另用票据区别当前任务和被覆盖的旧任务。"""

    pending: frozenset[str] = frozenset()
    waypoint_running: bool = False
    waypoint_ticket: int | None = None
    last_result_sequence: int = 0


class StationTask:
    """拥有一个窗口的命令生命周期；所有变更都在同一事件线程完成。"""

    def __init__(self) -> None:
        self._commands = CommandState()

    @property
    def commands(self) -> CommandState:
        return self._commands

    def queued(self, command: str) -> None:
        """先锁定操作。航点面板排队提示完成后才绑定新票。"""
        state = self._commands
        self._commands = replace(
            state, pending=state.pending | {command},
            waypoint_running=state.waypoint_running or command == "waypoints",
        )

    def discard(self, command: str) -> None:
        """结束名称互锁，不推断已收到当前航点终态。"""
        self._commands = replace(self._commands, pending=self._commands.pending - {command})

    def bind_waypoints(self, ticket: int) -> None:
        self._commands = replace(self._commands, waypoint_ticket=ticket)

    def receive(self, result: CommandResult) -> bool:
        """先登记增量游标和待办。过期航点仍须投影，但不得覆盖当前界面。"""
        state = self._commands
        current = result.command != "waypoints" or result.ticket == state.waypoint_ticket
        self._commands = replace(
            state,
            last_result_sequence=max(state.last_result_sequence, result.sequence),
            pending=state.pending - {result.command} if current and result.final else state.pending,
        )
        return current

    def finish_waypoints(self, ticket: int) -> bool:
        """终态已投影后清理运行标记，只有原票仍匹配才填满进度。"""
        matched = self._commands.waypoint_ticket == ticket
        self._commands = replace(self._commands, waypoint_running=False, waypoint_ticket=None)
        return matched

    def interrupt_waypoints(self, ticket: int | None) -> bool:
        """巡检被接管时只清理同一张票，后续迟到结果不得替新任务解锁。"""
        if ticket != self._commands.waypoint_ticket:
            return False
        self._commands = replace(
            self._commands, pending=self._commands.pending - {"waypoints"},
            waypoint_running=False, waypoint_ticket=None,
        )
        return True

    def reset_commands(self) -> None:
        """手动仿真会话清理本地待办和票据，保留同一客户端的结果游标。"""
        self._commands = CommandState(last_result_sequence=self._commands.last_result_sequence)
