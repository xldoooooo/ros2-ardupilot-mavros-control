"""上位机命令的两次准入与倒计时。只接收本次会话、任务和飞行状态，返回拒绝原因。"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Protocol

from ..models import VehicleSnapshot
from .models import UpstreamAction, UpstreamCommand


class FlightGates(Protocol):
    """只读取调用方在本次刷新已算出的许可，不重新计算硬件就绪条件。"""

    takeoff: bool
    waypoint_edit: bool
    waypoint_send: bool
    hover: bool
    land: bool
    flight_reason: str


@dataclass(frozen=True)
class Rejection:
    """投递时会话已切换的旧命令仅处理协议反馈，不覆盖当前窗口提示。"""

    reason: str
    feedback_only: bool = False


def is_landing(action: UpstreamAction) -> bool:
    """普通和紧急降落都能抢占倒计时，也都不受工作流忙碌互锁。"""
    return action in {UpstreamAction.LAND, UpstreamAction.EMERGENCY_LAND}


def before_refresh(
    command: UpstreamCommand, *, active: bool, mode: str, manual_confirmation: bool, countdown: bool,
) -> Rejection | None:
    """先拒绝投递期间的会话错配，再处理人工确认，最后判断倒计时抢占。"""
    if not active or mode not in {"simulation", "hardware"} or command.flight_type != int(mode == "simulation"):
        return Rejection("命令投递期间飞行会话已变化", feedback_only=True)
    if manual_confirmation and command.action in {
        UpstreamAction.STAGE_WAYPOINTS, UpstreamAction.EXECUTE_WAYPOINTS,
    }:
        return Rejection("正在人工确认航点，已保留本轮航线，请在任务结束或取消后重发")
    if countdown and not is_landing(command.action):
        return Rejection("上位机操作正在倒计时")
    return None


def after_refresh(
    action: UpstreamAction, gates: FlightGates, *, active: bool, mode: str,
    shutting_down: bool, busy: bool, inspecting: bool,
) -> str | None:
    """刷新后按当前环境与按钮许可判断。03、返航各有独立的组合准入顺序。"""
    if not active or mode not in {"simulation", "hardware"}:
        return "尚未启动仿真或连接实机"
    if shutting_down or (busy and not is_landing(action)):
        return "地面站工作流正忙或正在退出"
    if action is UpstreamAction.STAGE_WAYPOINTS:
        if inspecting:
            return "03 巡检未结束，已保留本轮航线及照片映射，请结束后重发 02"
        if not gates.waypoint_edit:
            return "当前任务状态不允许替换航点列表"
    if action is UpstreamAction.TAKEOFF and not gates.takeoff:
        return gates.flight_reason
    if is_landing(action) and not gates.land:
        return gates.flight_reason
    return None


def inspection_gate_error(
    snapshot: VehicleSnapshot, gates: FlightGates, *, has_points: bool, sequence_active: bool,
) -> str | None:
    """先检查可用航线和在途组合。03 必须从起飞开始，不能从空中开始执行。"""
    if not has_points:
        return "GUI 航点列表为空，请先下发命令 02"
    if sequence_active:
        return "已有上位机组合动作正在执行"
    if snapshot.vehicle_abnormal:
        return snapshot.vehicle_abnormal_reason or "无人机状态异常"
    if snapshot.armed:
        return "飞行器已在飞行，命令 03 必须从起飞开始"
    if not gates.takeoff:
        return gates.flight_reason
    return None


def return_conflict(snapshot: VehicleSnapshot, active_kind: str | None) -> str | None:
    """已有返航/降落组合或未起飞时，自动请求静默退出，业务命令显示拒绝。"""
    if active_kind in {"return", "low_power", "abnormal", "emergency"}:
        return "返航或降落组合已在执行"
    if not snapshot.armed:
        return "飞行器尚未起飞"
    return None


@dataclass(frozen=True)
class Countdown:
    """倒计时只保留初始模式与截止时间，定时器和弹窗由 UI 持有。"""

    mode: str
    deadline: float

    def active(self, snapshot: VehicleSnapshot, *, mode: str, shutting_down: bool, environment_active: bool) -> bool:
        """会话退出、模式切换或失去控制权时取消，不隐式续期。"""
        return (
            not shutting_down and environment_active and mode == self.mode
            and snapshot.onboard_available and snapshot.connected and snapshot.control_authority
        )

    def remaining(self, now: float) -> int:
        return max(0, math.ceil(self.deadline - now))
