"""V5 单会话任务状态。窗口提交事件并读取不可变快照，领域层不持有 UI 或通讯对象。"""

from __future__ import annotations

from dataclasses import dataclass, replace
from enum import Enum, auto
from typing import Protocol

from ..models import (
    CommandResult,
    VehicleSnapshot,
    WaypointFlightStrategy,
    WaypointReferenceGenerator,
    WaypointTrackingController,
)
from ..waypoint_io import RouteTag, Waypoint


@dataclass(frozen=True)
class CommandState:
    """本地待办按名称互锁，航点另用票据区别当前任务和被覆盖的旧任务。"""

    pending: frozenset[str] = frozenset()
    waypoint_running: bool = False
    waypoint_ticket: int | None = None
    last_result_sequence: int = 0


# 返航保留原来的 FCU local 四元组，经过原提交入口时才规范为 Waypoint。
FlightPoints = tuple[Waypoint | tuple[float, float, float, float], ...]


@dataclass(frozen=True, kw_only=True)
class ExecutionPlan:
    """确认时的内容与来源。该快照不替代提交时对当前坐标、策略和标记表的复核。"""

    waypoints: FlightPoints = ()
    point_indexes: tuple[int, ...] = ()
    photo_nos: tuple[str, ...] = ()
    strategy: WaypointFlightStrategy = WaypointFlightStrategy.STRAIGHT
    reference_generator: WaypointReferenceGenerator = WaypointReferenceGenerator.STEP_POSITION
    tracking_controller: WaypointTrackingController = WaypointTrackingController.POSITION_PD_DOB
    tag_search: bool = False
    # 适配航线只使用机载缓存。本地航线保留原始 Tag 表副本，避免引用可变编辑器。
    route_tags: tuple[tuple[int, RouteTag], ...] = ()
    coordinate_frame: str = ""
    command_id: str = ""
    client_no: str = ""
    flight_type: int | None = None
    # 本地执行没有 02；协议允许无业务编号的 02，须区分 None 与空串。
    staged_command_id: str | None = None


@dataclass(frozen=True)
class Progress:
    """单个阶段的可靠票据与待机截止时间。"""

    kind: str
    phase: str
    ticket: int | None = None
    standby_not_before: float = 0.0


@dataclass(frozen=True)
class Abort:
    reason: str


@dataclass(frozen=True)
class Complete:
    reason: str


class Action(Enum):
    """由界面在原调用位置执行 I/O，领域对象只选择下一步。"""

    WAYPOINTS = auto()
    LAND = auto()
    LANDED = auto()
    CHECK_HANGAR = auto()
    CLEAR_ABNORMAL = auto()


class FlightGates(Protocol):
    """仅读取本轮刷新已算出的许可。"""

    waypoint_send: bool
    hover: bool
    land: bool


class FlightSequence:
    """单轮组合动作。进度以值替换，轮次身份在嵌套事件循环中保持不变。"""

    def __init__(self, kind: str, phase: str, plan: ExecutionPlan, *, ticket: int | None = None):
        self._plan = plan
        self._progress = Progress(kind, phase, ticket)

    @property
    def plan(self) -> ExecutionPlan:
        return self._plan

    @property
    def progress(self) -> Progress:
        return self._progress

    @property
    def kind(self) -> str:
        return self._progress.kind

    @property
    def phase(self) -> str:
        return self._progress.phase

    @property
    def ticket(self) -> int | None:
        return self._progress.ticket

    @property
    def standby_not_before(self) -> float:
        return self._progress.standby_not_before

    def mark_abnormal(self) -> None:
        """返航和紧急降落保留正在执行的票据，只改变入库后的处理。"""
        self._progress = replace(self._progress, kind="abnormal")

    def begin_waypoints(self) -> None:
        """先退出 pending，再允许打开确认框或嵌套刷新。"""
        self._progress = replace(self._progress, phase="waypoints_submitting")

    def submitted(self, phase: str, ticket: int | None) -> Abort | None:
        """在发起方确认仍为本轮后，登记真实票据或给出原有取消原因。"""
        if ticket is None:
            return Abort({
                "takeoff": "起飞操作已取消或未进入发送队列",
                "waypoints": "航点阶段未进入本地发送队列",
                "land": "降落操作已取消或未进入发送队列",
            }[phase])
        self._progress = replace(self._progress, phase=phase, ticket=ticket)
        return None

    def result(self, result: object) -> Action | Abort | Complete | None:
        """只认本轮票据的可靠终态。LAND 须先把巡检反馈移交给媒体，再清票。"""
        if not isinstance(result, CommandResult) or not result.final or result.ticket != self.ticket:
            return None
        if not result.success:
            return Abort(f"{self.phase} 阶段失败：{result.message}")
        if self.phase == "takeoff":
            self._progress = Progress(self.kind, "waypoints_pending")
        elif self.phase == "waypoints":
            self._progress = Progress(self.kind, "land_pending")
        elif self.phase == "land":
            return Action.LANDED
        elif self.phase == "clear_abnormal":
            return Complete("异常已清除，允许发送待机 01")
        return None

    def landed(self) -> None:
        """可靠落地移交后先清票，再取待机策略与单调时钟。"""
        self._progress = Progress(self.kind, "standby")

    def wait_until(self, deadline: float) -> None:
        self._progress = replace(self._progress, standby_not_before=deadline)

    def drive(
        self, snapshot: VehicleSnapshot, gates: FlightGates, *, countdown: bool, now: float,
    ) -> Action | Complete | None:
        """每轮至多请求一个动作。倒计时允许降落抢占，期间不推进旧阶段。"""
        if countdown:
            return None
        if self.phase == "waypoints_pending" and snapshot.armed:
            allowed = gates.waypoint_send if self.kind == "inspection" else gates.hover
            return Action.WAYPOINTS if allowed else None
        if self.phase == "land_pending":
            if not snapshot.armed:
                self._progress = Progress(self.kind, "standby", standby_not_before=now)
                return None
            if gates.land:
                self._progress = Progress(self.kind, "land_submitting")
                return Action.LAND
        if self.phase == "standby" and not snapshot.armed and now >= self.standby_not_before:
            if self.kind == "inspection":
                return Complete("巡检已降落且待机延时结束")
            return Action.CHECK_HANGAR
        return None

    def hangar_checked(
        self, snapshot: VehicleSnapshot, *, in_hangar: bool, mode: str,
    ) -> Action | Complete | None:
        """沿用仿真库外完成规则，实机仍须满足机库阈值。"""
        if not in_hangar and mode != "simulation":
            return None
        if self.kind == "abnormal" and snapshot.vehicle_abnormal:
            return Action.CLEAR_ABNORMAL
        return Complete("已降落且位于机库阈值内")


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
