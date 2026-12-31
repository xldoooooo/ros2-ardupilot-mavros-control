"""ground_station 连接、恢复维护与被动通讯检测。状态只在接收事件的线程中替换。
外部负责启动工作线程、读取设备快照及显示结果。
"""

from __future__ import annotations

from collections.abc import Callable, Iterator
from dataclasses import dataclass, field, replace
from enum import Enum, auto

from .config import INTERFACE_VERSION
from .models import VehicleSnapshot
from .upstream.sequence import StationTask


@dataclass(eq=False)
class StationSource:
    """每个客户端保留独立的命令、抓拍游标，切回旧实例不会重放已消费的事件。"""

    client: object
    environment: object
    task: StationTask = field(default_factory=StationTask)
    capture_cursor: int = 0
    cleanup_required: bool = False  # 清理失败后即使连接已失效，下一次切换仍要重试。


def can_prepare_hardware(snapshot: VehicleSnapshot) -> bool:
    """调度和实际请求前共用。高度不一致时不占用原点事务，保留重启入口。"""
    return (
        snapshot.onboard_available and not snapshot.endpoint_conflict
        and snapshot.interface_version == INTERFACE_VERSION and snapshot.control_authority
        and snapshot.connected and snapshot.on_ground and not snapshot.flight_active
        and not snapshot.reboot_in_progress and not snapshot.origin_pending and snapshot.height_ready
    )


class AutomaticAction(Enum):
    """已有实机会话只补齐初始化，不重新申请会话。"""

    CONNECT = auto()
    MAINTAIN = auto()


class SetupEffect(Enum):
    """环境完成回调中必须按顺序处理的界面和上位机事件。"""

    RESET_EDITOR = auto()
    SESSION_ENDED = auto()
    MAINTENANCE_FAILED = auto()


@dataclass(frozen=True)
class ConnectionState:
    """完整连接与维护共用互锁；被动通讯检测从不改变当前控制会话。"""

    active: bool = False
    mode: str = "none"
    pending_mode: str = "none"
    busy: bool = False
    maintenance: bool = False
    recovery_required: bool = False
    retry_at: float = 0.
    communication_busy: bool = False
    cancel_pending: bool = False

    @property
    def locked(self) -> bool:
        return self.busy or self.communication_busy

    @property
    def hardware_active(self) -> bool:
        return self.active and self.mode == "hardware"

    @property
    def recovery_pending(self) -> bool:
        return self.mode == "hardware" and self.recovery_required

    def can_disconnect(self, kind: str) -> bool:
        return self.mode == kind or (self.busy and self.pending_mode == kind)


class ConnectionWorkflow:
    """同一会话的操作与恢复记录；时钟按事件读取，保留同步完成及嵌套回调顺序。"""

    def __init__(self, *, clock: Callable[[], float], retry_interval: float, source: StationSource | None = None):
        self._clock = clock
        self._retry_interval = retry_interval
        self._state = ConnectionState()
        self.source = source
        self.operation = object()

    def bind_source(self, source: StationSource, bind_preview: Callable, **preview) -> None:
        """只能在空闲时一次更换控制、环境和预览，撤销上次工作线程的回调。"""
        if self._state.active or self._state.locked:
            raise RuntimeError("请先结束当前会话并等待清理")
        self.operation = object()
        bind_preview(getattr(source.client, "preview_samples", None), **preview)
        self.source = source

    def switch_error(self, snapshot: VehicleSnapshot, *, pending: bool, confirming: bool) -> str:
        """打开设置前及确认后重读。状态不明时保留当前连接与应急操作。"""
        if self._state.locked or self._state.maintenance or pending:
            return "连接、维护或任务尚未完成，请先等待或明确断开"
        if confirming:
            return "请先完成当前确认或倒计时"
        if snapshot.flight_active:
            return "当前飞行尚未结束，不能切换到仿真"
        has_session = self._state.active or self._state.mode != "none" or snapshot.connected or snapshot.onboard_available
        if has_session and (not snapshot.onboard_available or not snapshot.connected or not snapshot.on_ground
                            or snapshot.endpoint_conflict or snapshot.interface_version != INTERFACE_VERSION
                            or snapshot.reboot_in_progress or snapshot.origin_pending or snapshot.calibration_active):
            return "无法确认当前飞行器已安全落地并空闲，请检查连接或明确断开"
        return ""

    @property
    def state(self) -> ConnectionState:
        return self._state

    def bind_session(self, *, active: bool, mode: str) -> None:
        """接入已有会话时不推断重试、维护或检测状态。"""
        self._state = replace(self._state, active=active, mode=mode)

    def preference_changed(self) -> None:
        self._state = replace(self._state, retry_at=0.)

    def _schedule_retry(self) -> None:
        deadline = self._clock() + self._retry_interval
        self._state = replace(self._state, retry_at=deadline)

    def observe(self, snapshot: VehicleSnapshot) -> None:
        """快速刷新须立即记录掉线；遥测恢复不能代替原点和消息频率维护成功。"""
        if (self._state.hardware_active and not self._state.recovery_required
                and (not snapshot.onboard_available or not snapshot.connected
                     or not snapshot.control_authority or snapshot.reboot_in_progress)):
            self._state = replace(self._state, recovery_required=True)

    def automatic_action(
        self, *, read_snapshot: Callable[[], VehicleSnapshot], enabled: Callable[[], bool],
    ) -> AutomaticAction | None:
        """先检查互锁和退避，再读取遥测。自动连接选项只约束新建会话。"""
        if self._state.locked or self._state.mode == "simulation" or self._clock() < self._state.retry_at:
            return None
        snapshot = read_snapshot()
        if self._state.hardware_active:
            self.observe(snapshot)
            if not can_prepare_hardware(snapshot):
                return None
            if (not self._state.recovery_required and snapshot.origin_confirmed
                    and snapshot.message_rates_configured):
                return None
            self._schedule_retry()
            self._state = replace(self._state, maintenance=True)
            return AutomaticAction.MAINTAIN
        if not enabled():
            return None
        self._schedule_retry()
        return AutomaticAction.CONNECT

    def setup_started(self, mode: str) -> None:
        """先锁定入口，再投影启动进度或调用后端；后端允许同步完成。"""
        self.operation = object()
        self._state = replace(self._state, pending_mode=mode, busy=True)

    def setup_declined(self, *, maintenance: bool = False) -> None:
        """保留原区别：完整启动未排队只解除互锁，维护还撤销待定模式。"""
        self.operation = object()
        if maintenance:
            self._state = replace(self._state, busy=False, maintenance=False, pending_mode="none")
        else:
            self._state = replace(self._state, busy=False)

    def setup_finished(self, success: bool) -> Iterator[SetupEffect]:
        """先解锁，再让编辑器清空选择，最后切换会话。维护失败只标记待恢复。"""
        self._state = replace(self._state, busy=False)
        if self._state.maintenance:
            self._state = replace(self._state, maintenance=False, pending_mode="none")
            self._schedule_retry()
            self._state = replace(self._state, recovery_required=not success)
            if not success:
                yield SetupEffect.MAINTENANCE_FAILED
            return

        yield SetupEffect.RESET_EDITOR
        self._state = replace(
            self._state, active=success, mode=self._state.pending_mode if success else "none", pending_mode="none",
        )
        self._schedule_retry()
        if success and self._state.hardware_active:
            # 首次持权也必须用本次会话配置的原点完成一次维护。
            self._state = replace(self._state, recovery_required=True, retry_at=0.)
        elif success:
            self._state = replace(self._state, recovery_required=False)
        else:
            yield SetupEffect.SESSION_ENDED

    def communication_started(self) -> None:
        self.operation = object()
        self._state = replace(self._state, communication_busy=True, cancel_pending=False)

    def cancellation_requested(self) -> None:
        """只在后端接受取消后记录，等待原检测的完成信号。"""
        self._state = replace(self._state, cancel_pending=True)

    def communication_ended(self, message: str = "") -> bool:
        """返回是否取消。未进入队列也只清理检测状态。"""
        cancelled = self._state.cancel_pending or "已取消" in message
        self._state = replace(self._state, communication_busy=False, cancel_pending=False)
        return cancelled

    def cleanup_started(self) -> None:
        self.operation = object()
        self._state = replace(self._state, busy=True)

    def cleanup_finished(self, *, success: bool = True) -> None:
        """沿用重试时刻和掉线记录；后续新连接成功才清除恢复要求。"""
        if self.source is not None:
            self.source.cleanup_required = not success
        self._state = replace(self._state, busy=False, active=False, mode="none", pending_mode="none")
