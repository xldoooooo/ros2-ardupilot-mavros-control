"""两版 GUI 共用的巡检失败归属。02 暂存，03 接手，可靠落地后由媒体投影器接手。"""

from __future__ import annotations

from ..models import FlightMode, VehicleSnapshot
from .models import UpstreamCommand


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


def interruption_reason(sequence, snapshot: VehicleSnapshot) -> tuple[str, str] | None:
    """先看连接，再判定活动巡检的接管和意外落地。两版窗口只共用 kind 和 phase。"""
    if not snapshot.onboard_available or not snapshot.connected:
        return (
            "机载连接中断" if not snapshot.onboard_available else "飞控连接中断",
            f"机载在线={snapshot.onboard_available}，飞控连接={snapshot.connected}",
        )
    if not sequence or sequence.kind != "inspection" or sequence.phase == "standby":
        return None
    if snapshot.active_mode is FlightMode.FAILSAFE:
        return "失联保护", snapshot.failsafe_reason or snapshot.status_message
    if snapshot.active_mode is FlightMode.IDLE and "模式被外部切换" in snapshot.failsafe_reason:
        return "外部接管", snapshot.failsafe_reason
    if snapshot.active_mode is FlightMode.KEYBOARD:
        return "地面站手动接管", snapshot.status_message or "切换到键盘模式"
    if not snapshot.control_authority:
        return "控制权丢失", f"租约持有者={snapshot.lease_owner}"
    if sequence.phase in {"waypoints", "land_pending"} and not snapshot.armed:
        return "飞行意外结束", "未收到巡检降落终态，飞机已解除武装"
    return None


class InspectionFeedback:
    """只跟踪尚未交给媒体队列的一轮任务，额外拒绝的 02 不得打断原巡检。"""

    def __init__(self, window):
        self.window = window
        self.current: UpstreamCommand | None = None

    def finish(self) -> None:
        """保留表格供手动操作，已消费的上位机航线须重新下发。"""
        self.current = None
        if self.window._upstream_route is not None:
            self.window._upstream_route_error = "本轮巡检已结束"

    def reject(self, command: UpstreamCommand, detail: str) -> None:
        """在 GUI 拒绝时处理独立航线和首次执行请求，重复执行不改变在途任务。"""
        if command.command_no == "02":
            self._report(command, "航线未被接受", detail, False)
        elif command.command_no == "03" and self.current and self.current.command_no == "02":
            self.current = command
            self.fail("航点检查未通过" if "预检失败" in detail else "起飞检查未通过", detail)

    def _report(self, command, summary, detail, interrupt):
        win = self.window
        # 拒绝与组合终止已有完整日志，避免在同一轮重复打印整份航点清单。
        context = "" if "巡检航点预检失败" in detail else f"：{detail}"
        win._events.warn("upstream", f"巡检未完成 0D (id={command.command_id}) {summary}{context}")
        try:
            win._upstream.report_inspection_failure(command, summary, interrupt=interrupt)
        except Exception as exc:
            win._events.error("upstream", f"巡检 0D 排队失败：{exc}")

    def fail(self, summary: str, detail: str) -> None:
        """先消费归属，后续迟到回执、重复断线和清理不能再次终结。"""
        command = self.current
        if command is None:
            return
        win = self.window
        self.finish()
        self._report(command, summary, detail, True)
        if win._upstream_sequence is None:
            try:
                win._upstream.release_standby()
            except Exception as exc:
                win._events.warn("upstream", f"待机状态解锁失败：{exc}")

    def interrupt(self, summary: str, detail: str) -> None:
        """只终止巡检编排，不下发任何飞控命令，也不影响已落地的媒体任务。"""
        if self.current is None:
            return
        win = self.window
        sequence = win._upstream_sequence
        self.fail(summary, detail)
        if sequence and sequence.kind == "inspection" and sequence.phase != "standby":
            # 掉电或外部接管时原票据可能永远没有回执，不能一直锁住下一轮。
            if sequence.phase == "waypoints" and win._active_waypoint_ticket == sequence.ticket:
                win._active_waypoint_ticket = None
                win._waypoint_running = False
                win._pending_commands.discard("waypoints")
                win.waypoints.set_result(summary, running=False)
            elif sequence.phase in ("takeoff", "land") and sequence.ticket is not None:
                win._pending_commands.discard(sequence.phase)
            win._abort_upstream_sequence(detail)

    def observe(self, snapshot: VehicleSnapshot) -> None:
        """先消费可靠结果，再处理可能永远收不到终态的掉电、失联或外部切模。"""
        if self.current is None:
            return
        reason = interruption_reason(self.window._upstream_sequence, snapshot)
        if reason is not None:
            self.interrupt(*reason)
