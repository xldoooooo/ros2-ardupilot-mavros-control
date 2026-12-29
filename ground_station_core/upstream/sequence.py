"""旧地面站的单轮组合动作。执行副本与可变进度分开，不持有窗口或通讯对象。"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum, auto
from typing import Protocol

from ..models import (
    CommandResult,
    VehicleSnapshot,
    WaypointFlightStrategy,
    WaypointReferenceGenerator,
    WaypointTrackingController,
)
from ..waypoint_io import Waypoint
from .models import UpstreamAction


# 返航仍使用原有的 FCU local 四元组，提交时才走统一航点校验。
FlightPoints = tuple[Waypoint | tuple[float, float, float, float], ...]


@dataclass(frozen=True, kw_only=True)
class ExecutionPlan:
    """确认时的执行副本。坐标与命令来源供核对，不替代提交时的实时检查。"""

    waypoints: FlightPoints
    point_indexes: tuple[int, ...]
    photo_nos: tuple[str, ...]
    strategy: WaypointFlightStrategy
    reference_generator: WaypointReferenceGenerator
    tracking_controller: WaypointTrackingController
    tag_search: bool
    command_id: str
    coordinate_frame: str
    client_no: str
    flight_type: int | None
    # None 表示未经过 02；旧工具可以发送没有业务编号的 02，此时保留空串。
    staged_command_id: str | None
    # 旧编辑器不接受完整 Tag 表，航点携带 Tag ID，参数沿用机载配置。
    route_tags: None = None


@dataclass(init=False)
class FlightSequence:
    """单轮进度。保留旧入口和字段读取方式，Qt 重入期间仍按这个对象认领本轮。"""

    kind: str
    phase: str
    plan: ExecutionPlan
    ticket: int | None
    standby_not_before: float

    def __init__(
        self, kind: str, phase: str, waypoints: FlightPoints = (),
        point_indexes: tuple[int, ...] = (), photo_nos: tuple[str, ...] = (),
        strategy: WaypointFlightStrategy = WaypointFlightStrategy.STRAIGHT,
        reference_generator: WaypointReferenceGenerator = WaypointReferenceGenerator.STEP_POSITION,
        tracking_controller: WaypointTrackingController = WaypointTrackingController.POSITION_PD_DOB,
        ticket: int | None = None, standby_not_before: float = 0.0,
        command_id: str = "", tag_search: bool = False, *,
        coordinate_frame: str = "", client_no: str = "", flight_type: int | None = None,
        staged_command_id: str | None = None,
    ) -> None:
        """只保留值对象，不引用命令原文、航点编辑器或可变 Tag 表。"""
        self.kind = kind
        self.phase = phase
        self.ticket = ticket
        self.standby_not_before = standby_not_before
        self.plan = ExecutionPlan(
            waypoints=tuple(waypoints), point_indexes=tuple(point_indexes), photo_nos=tuple(photo_nos),
            strategy=strategy, reference_generator=reference_generator,
            tracking_controller=tracking_controller, tag_search=tag_search,
            coordinate_frame=coordinate_frame, client_no=client_no, flight_type=flight_type,
            command_id=command_id, staged_command_id=staged_command_id,
        )

    @property
    def waypoints(self) -> FlightPoints:
        return self.plan.waypoints

    @property
    def point_indexes(self) -> tuple[int, ...]:
        return self.plan.point_indexes

    @property
    def photo_nos(self) -> tuple[str, ...]:
        return self.plan.photo_nos

    @property
    def strategy(self) -> WaypointFlightStrategy:
        return self.plan.strategy

    @property
    def reference_generator(self) -> WaypointReferenceGenerator:
        return self.plan.reference_generator

    @property
    def tracking_controller(self) -> WaypointTrackingController:
        return self.plan.tracking_controller

    @property
    def tag_search(self) -> bool:
        return self.plan.tag_search

    @property
    def command_id(self) -> str:
        return self.plan.command_id


@dataclass(frozen=True)
class Advance:
    """进入新阶段。巡检落地必须先移交失败归属，再清票和读取待机策略。"""

    phase: str
    ticket: int | None = None
    finish_inspection: bool = False


@dataclass(frozen=True)
class Abort:
    reason: str


@dataclass(frozen=True)
class Complete:
    reason: str


def can_preempt_countdown(action: UpstreamAction) -> bool:
    """普通降落和紧急降落都可以打断上位机倒计时。"""
    return action in {UpstreamAction.LAND, UpstreamAction.EMERGENCY_LAND}


@dataclass(frozen=True)
class Countdown:
    """只保存开始时的模式和截止时间，定时器与对话框仍由窗口管理。"""

    mode: str
    deadline: float

    def active(
        self, snapshot: VehicleSnapshot, *, mode: str, shutting_down: bool, environment_active: bool,
    ) -> bool:
        """会话退出、模式变化或失去控制权时取消，不隐式续期。"""
        return (
            not shutting_down and environment_active and mode == self.mode
            and snapshot.onboard_available and snapshot.connected and snapshot.control_authority
        )

    def remaining(self, now: float) -> int:
        return max(0, math.ceil(self.deadline - now))


def submission_transition(
    current: FlightSequence | None, submitted: FlightSequence, phase: str, ticket: int | None,
) -> Advance | Abort | None:
    """审批可能嵌套刷新。先认领原对象，再处理取消或登记新票，不能按字段相等认领。"""
    if current is not submitted:
        return None
    if ticket is None:
        return Abort({
            "takeoff": "起飞操作已取消或未进入发送队列",
            "waypoints": "航点阶段未进入本地发送队列",
            "land": "降落操作已取消或未进入发送队列",
        }[phase])
    # 起飞在弹窗前已经进入阶段，航点和降落则要退出 submitting。
    return Advance(submitted.phase if phase == "takeoff" else phase, ticket=ticket)


def result_transition(
    sequence: FlightSequence | None, result: object,
) -> Advance | Abort | Complete | None:
    """只认本轮票据的可靠终态。窗口按返回值执行移交、清票和待机副作用。"""
    if not isinstance(result, CommandResult) or not result.final:
        return None
    if sequence is None or result.ticket != sequence.ticket:
        return None
    if not result.success:
        return Abort(f"{sequence.phase} 阶段失败：{result.message}")
    if sequence.phase == "takeoff":
        return Advance("waypoints_pending")
    if sequence.phase == "waypoints":
        return Advance("land_pending")
    if sequence.phase == "land":
        return Advance("standby", finish_inspection=sequence.kind == "inspection")
    if sequence.phase == "clear_abnormal":
        return Complete("异常已清除，允许发送待机 01")
    return None


class FlightGates(Protocol):
    """只读取本次刷新已经计算的三个许可，避免业务层依赖界面。"""

    waypoint_send: bool
    hover: bool
    land: bool


class DriveAction(Enum):
    """每次只请求下一项动作，时钟和机库判定仍按需、按原顺序读取。"""

    SUBMIT_WAYPOINTS = auto()
    SUBMIT_LAND = auto()
    ENTER_STANDBY = auto()
    CHECK_STANDBY = auto()
    CHECK_HANGAR = auto()
    CLEAR_ABNORMAL = auto()


def drive_action(
    sequence: FlightSequence, snapshot: VehicleSnapshot, gates: FlightGates, *, countdown: bool,
) -> DriveAction | None:
    """倒计时可被 LAND 抢占，期间不推进旧阶段。返航允许覆盖在途任务。"""
    if countdown:
        return None
    if sequence.phase == "waypoints_pending" and snapshot.armed:
        allowed = gates.waypoint_send if sequence.kind == "inspection" else gates.hover
        return DriveAction.SUBMIT_WAYPOINTS if allowed else None
    if sequence.phase == "land_pending":
        if not snapshot.armed:
            return DriveAction.ENTER_STANDBY
        return DriveAction.SUBMIT_LAND if gates.land else None
    if sequence.phase == "standby" and not snapshot.armed:
        return DriveAction.CHECK_STANDBY
    return None


def standby_action(sequence: FlightSequence, now: float) -> DriveAction | Complete | None:
    """巡检在末点落地即已完成，待机 01 仍由投影器独立检查机库位置。"""
    if now < sequence.standby_not_before:
        return None
    if sequence.kind == "inspection":
        return Complete("巡检已降落且待机延时结束")
    return DriveAction.CHECK_HANGAR


def hangar_action(
    sequence: FlightSequence, snapshot: VehicleSnapshot, *, in_hangar: bool, mode: str,
) -> DriveAction | Complete | None:
    """保留仿真允许库外完成的旧约定，实机必须满足机库阈值。"""
    if not in_hangar and mode != "simulation":
        return None
    if sequence.kind == "abnormal" and snapshot.vehicle_abnormal:
        return DriveAction.CLEAR_ABNORMAL
    return Complete("已降落且位于机库阈值内")
