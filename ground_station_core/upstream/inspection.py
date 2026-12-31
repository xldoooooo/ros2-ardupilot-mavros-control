"""ground_station 巡检映射与失败归属。02 暂存，03 接手，可靠落地后由媒体投影器接手。"""

from __future__ import annotations

from dataclasses import dataclass, replace

from ..models import FlightMode, VehicleSnapshot
from .models import UpstreamCommand
from .route_adapter import AdaptedRoute


def failure_summary(detail: str, phase: str) -> str:
    """只返回固定短语，严禁把机载原文、参数或路径直接发到上位机。"""
    for words, summary in (
        (("预检失败", "校准点仅支持"), "航点检查未通过"),
        (("校准", "寻码", "Tag"), "校准失败"),
        (("失联", "租约超时"), "失联保护"),
        (("模式被外部切换", "遥控器"), "外部接管"),
        (("接管", "覆盖"), "任务被接管"),
        (("保护",), "飞行安全保护"),
        (("取消",), "操作已取消"),
    ):
        if any(word in detail for word in words):
            return summary
    if phase == "takeoff":
        return "起飞失败"
    if phase.startswith("land"):
        return "降落失败"
    return "巡检未完成"


def operator_feedback(snapshot: VehicleSnapshot, detail: str, *, pending: bool = False) -> str:
    """用当前快照提示操作员核对事项，持权方和详细原因只留在地面站。"""
    status = "巡检结果未知" if pending else "巡检已中断"
    if not snapshot.onboard_available or not snapshot.connected:
        action = "飞行状态未知，请核对连接"
    elif not snapshot.armed:
        action = "请核对机载进度" if pending else "未武装"
    else:
        mode = snapshot.active_mode
        if mode is FlightMode.FAILSAFE or (mode is FlightMode.LAND and snapshot.failsafe_reason):
            action = "请核对机载保护"
        elif mode is FlightMode.KEYBOARD or (mode is FlightMode.IDLE and "模式被外部切换" in snapshot.failsafe_reason):
            action = "请核对人工接管"
        elif not snapshot.control_authority:
            action = "请确认接管方"
        else:
            action = "请核对机载进度" if pending else "请人工核对飞行状态"
        owner = snapshot.lease_owner if snapshot.lease_active else ""
        action = f"{action} · {mode.value} · 持权 {owner or '无'}"
    return f"{status}，{action}" + (f" · {detail}" if detail else "")


@dataclass(frozen=True)
class Failure:
    """0D 只携带固定摘要。详细原因留给本地日志。"""

    command: UpstreamCommand
    summary: str
    detail: str
    interrupt: bool


def rejected_without_mission(command: UpstreamCommand, detail: str, *, local_draft: bool) -> Failure | None:
    """未认领任务的 02 单独回报。隔离端直接飞本地草稿时，首次业务身份是 03。"""
    if command.command_no == "02":
        return Failure(command, "航线未被接受", detail, False)
    if (command.command_no == "03" and local_draft
            and command.received_session and command.received_session.session_id):
        return Failure(command, "起飞检查未通过", detail, False)
    return None


@dataclass(frozen=True)
class InspectionState:
    """02 的原始映射与适配副本分存，03 起飞前才切换实际执行映射。"""

    command: UpstreamCommand | None = None
    route: AdaptedRoute | None = None
    route_error: str = ""
    point_indexes: tuple[int, ...] = ()
    photo_nos: tuple[str, ...] = ()

    def accepts_execution(self, command: UpstreamCommand) -> bool:
        """03 可以选本地草稿，但不能认领另一来源的 02。"""
        staged = self.command
        return not staged or staged.command_no != "02" or (
            staged.origin == command.origin and staged.received_session == command.received_session
        )

    def mapping(self, count: int) -> tuple[tuple[int, ...], tuple[str, ...]]:
        """适配副本使用自己的点号和照片，否则按编辑表长度分别检查。"""
        if self.route is not None:
            return self.route.point_indexes, self.route.photo_nos
        indexes = self.point_indexes if len(self.point_indexes) == count else tuple(range(1, count + 1))
        return indexes, self.photo_nos if len(self.photo_nos) == count else ()


class Inspection:
    """单轮的业务身份和编辑映射。可靠落地后，后续反馈交给媒体投影器。"""

    def __init__(self) -> None:
        self._state = InspectionState()

    @property
    def state(self) -> InspectionState:
        return self._state

    def invalidate(self, reason: str) -> None:
        """撤销执行副本，保留界面上的旧列表，禁止拒绝后 03 回退到该列表。"""
        self._state = replace(self._state, route=None, route_error=reason)

    def stage(self, command: UpstreamCommand, route: AdaptedRoute) -> None:
        """02 列表替换完成后再绑定业务号；编辑同步信号可能先写入顺序号。"""
        self._state = InspectionState(command, route, "", command.point_indexes, command.photo_nos)

    def use_route(self, route: AdaptedRoute) -> None:
        self._state = replace(self._state, point_indexes=route.point_indexes, photo_nos=route.photo_nos)

    def local_order(self, count: int) -> None:
        self._state = replace(self._state, point_indexes=tuple(range(1, count + 1)), photo_nos=())

    def execute(self, command: UpstreamCommand) -> None:
        self._state = replace(self._state, command=command)

    def finish(self) -> None:
        """保留表格供手动操作，已消费的上位机航线须重新下发。"""
        error = "本轮巡检已结束" if self._state.route is not None else self._state.route_error
        self._state = replace(self._state, command=None, route_error=error)

    def reject(self, command: UpstreamCommand, detail: str) -> Failure | None:
        """额外拒绝的 02 不影响在途巡检；首次拒绝 03 由执行命令认领。"""
        current = self._state.command
        if (command.command_no == "03" and current and current.command_no == "02"
                and self._state.accepts_execution(command)):
            self.execute(command)
            return self.fail("航点检查未通过" if "预检失败" in detail else "起飞检查未通过", detail)
        return rejected_without_mission(command, detail, local_draft=current is None and not self._state.route_error)

    def fail(self, summary: str, detail: str) -> Failure | None:
        """先消费归属，后续迟到回执、重复断线和清理不能再次终结。"""
        command = self._state.command
        if command is None:
            return None
        self.finish()
        return Failure(command, summary, detail, True)


def interruption_reason(snapshot: VehicleSnapshot, phase: str | None) -> tuple[str, str] | None:
    """02 仅检查连接；03 按既有优先级判断接管、失联和意外落地。"""
    if not snapshot.onboard_available or not snapshot.connected:
        return (
            "机载连接中断" if not snapshot.onboard_available else "飞控连接中断",
            f"机载在线={snapshot.onboard_available}，飞控连接={snapshot.connected}",
        )
    if phase is None or phase == "standby":
        return None
    if snapshot.active_mode is FlightMode.FAILSAFE:
        return "失联保护", snapshot.failsafe_reason or snapshot.status_message
    if snapshot.active_mode is FlightMode.IDLE and "模式被外部切换" in snapshot.failsafe_reason:
        return "外部接管", snapshot.failsafe_reason
    if snapshot.active_mode is FlightMode.KEYBOARD:
        return "地面站手动接管", snapshot.status_message or "切换到键盘模式"
    if not snapshot.control_authority:
        return "控制权丢失", f"租约持有者={snapshot.lease_owner}"
    if phase in {"waypoints", "land_pending"} and not snapshot.armed:
        return "飞行意外结束", "未收到巡检降落终态，飞机已解除武装"
    return None
