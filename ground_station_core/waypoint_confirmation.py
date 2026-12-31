"""人工航点确认的原始意图与复核规则。只比较值，不保存控制器或弹窗。"""

from __future__ import annotations

from dataclasses import dataclass

from .models import (
    MotionGuardMode, VehicleSnapshot, WaypointFlightStrategy, WaypointReferenceGenerator, WaypointTrackingController,
    motion_guard_error,
)
from .waypoint_io import WaypointCollection


# Flight strategy, reference, tracking and motion protection locked at takeoff.
Configuration = tuple[
    WaypointFlightStrategy, WaypointReferenceGenerator, WaypointTrackingController, MotionGuardMode | int,
]


@dataclass(frozen=True)
class CommandOrigin:
    """同类站点同址重连不改变归属，临时站与同址固定站独立。"""

    url: str
    client_no: str
    flight_type: int
    temporary: bool = False


@dataclass(frozen=True)
class WaypointSession:
    """只记录连接和客户端的值身份，组合跨阶段也不持有控制器。"""

    source_id: str
    domain_id: int | None
    mode: str
    active: bool
    station: CommandOrigin | None = None
    connection_generation: int | None = None
    lease_generation: int | None = None
    client_instance: int | None = None
    session_id: str = ""

    @property
    def authorized(self) -> bool:
        """缺少确认身份或持权失效时不得用客户端当前值补全。"""
        return (
            self.active and bool(self.client_instance) and self.connection_generation is not None
            and bool(self.lease_generation)
        )

    def confirmed_options(self, snapshot: VehicleSnapshot | None = None) -> dict:
        """所有控制入口都须使用输入时确认的代次。"""
        if not self.authorized:
            raise ValueError("未持有有效控制权，请重新确认")
        options = {
            "confirmed_generation": self.connection_generation,
            "confirmed_lease_generation": self.lease_generation,
        }
        if snapshot is not None:
            options["confirmed_navigation"] = (snapshot.navigation_frame, snapshot.navigation_map)
        return options

    def rejection(
        self, session: WaypointSession, previous: VehicleSnapshot, snapshot: VehicleSnapshot, *, same_client: bool,
    ) -> str | None:
        """起飞和航点共用会话、持权、坐标与当前任务复核，允许正常位姿更新。"""
        if not same_client or self != session:
            return "连接会话已改变"
        if (not self.authorized or not previous.control_authority or not snapshot.control_authority
                or snapshot.lease_owner != previous.lease_owner
                or snapshot.lease_active != previous.lease_active
                or snapshot.lease_generation != previous.lease_generation
                or self.lease_generation != snapshot.lease_generation):
            return "控制权已改变"
        if (snapshot.navigation_frame != previous.navigation_frame
                or snapshot.navigation_map != previous.navigation_map):
            return "导航坐标系或地图已改变"
        if (snapshot.active_mode != previous.active_mode
                or snapshot.active_command_identity != previous.active_command_identity):
            return "当前飞行任务已改变"
        return None


def _onboard_configuration(snapshot: VehicleSnapshot) -> Configuration:
    return (
        snapshot.flight_strategy, snapshot.locked_reference_generator,
        snapshot.locked_tracking_controller, snapshot.locked_motion_guard,
    )


@dataclass(frozen=True)
class ManualConfirmation:
    """一份提交意图贯穿实验组合警告和最终确认，不随刷新或等待时间改变。"""

    session: WaypointSession
    snapshot: VehicleSnapshot
    points: WaypointCollection
    configuration: Configuration

    def rejection(
        self, snapshot: VehicleSnapshot, *, session: WaypointSession, same_client: bool,
        points: WaypointCollection, selected: Configuration, waypoint_send: bool,
    ) -> str | None:
        """依序检查连接、权限、任务、编辑内容和实时许可。位姿及坐标变换更新不取消确认。"""
        previous = self.snapshot
        if reason := self.session.rejection(session, previous, snapshot, same_client=same_client):
            return reason
        if points != self.points:
            return "航点列表已改变"
        onboard = _onboard_configuration(snapshot)
        if (
            self.configuration != selected
            or snapshot.waypoint_configuration_locked != previous.waypoint_configuration_locked
            or (snapshot.waypoint_configuration_locked and onboard != self.configuration)
            or onboard != _onboard_configuration(previous)
        ):
            return "航点配置已改变"
        if reason := motion_guard_error(selected[0], selected[3], snapshot):
            return reason
        if not waypoint_send:
            return "当前飞行状态不允许发送航点"
        return None
