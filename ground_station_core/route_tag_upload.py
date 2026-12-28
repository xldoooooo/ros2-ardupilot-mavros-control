"""在地面站 ROS 线程内异步保存航线 Tag。仅确认缓存生效后才允许发送同一份航点。"""

from __future__ import annotations

import math
import time

from .config import INTERFACE_VERSION, TAG_SEARCH_PROTOCOL
from .models import CommandRequest, FlightMode, VehicleSnapshot
from .waypoint_io import RouteTag, WaypointCollection

_STATUS = "/correction_service/status"
_SERVICE = "/correction_service/configure_tags"
# 整个阶段使用与飞行服务收据相同的等待预算，不阻塞心跳、接管和降落。
_TIMEOUT = 6.0


def validate_route_tags(points: WaypointCollection, tags: dict[int, RouteTag]) -> None:
    """纯 ID 文件沿用缓存。只要提供一份位姿，就必须完整覆盖本航线的校准 ID。"""
    if not tags:
        return
    required = {p.calibration_tag_id for p in points if p.is_calibration}
    if required != tags.keys():
        missing = sorted(required - tags.keys())
        if missing:
            raise ValueError(f"航线缺少 Tag {missing} 的完整配置，不能混用机载缓存")
        raise ValueError("航线含未引用的 Tag 配置")
    for tag_id, tag in tags.items():
        try:
            tag.validate()
        except ValueError as exc:
            raise ValueError(f"Tag {tag_id}：{exc}") from exc


def _check_flight(previous: VehicleSnapshot, current: VehicleSnapshot) -> None:
    """等待时飞行链路、任务或导航状态改变，旧提交不得恢复。"""
    if not (current.onboard_available and current.interface_version == INTERFACE_VERSION
            and current.connected and current.armed and current.control_authority
            and current.lease_active and current.navigation_ready and current.local_position_valid
            and current.thrust_mode_verified and current.navigation_frame == "odom"
            and current.active_mode in (FlightMode.HOVER, FlightMode.KEYBOARD)):
        raise ValueError("请在持权、定位有效且没有运行中航点任务时发送航线")
    if (current.endpoint_conflict or current.setpoint_conflict or current.vehicle_abnormal
            or current.reboot_in_progress or current.calibration_active):
        raise ValueError("飞机状态异常、客户端冲突或校准进行中")
    fields = ("lease_owner", "active_mode", "active_command_sequence", "navigation_frame",
              "navigation_map", "flight_strategy", "waypoint_configuration_locked",
              "locked_reference_generator", "locked_tracking_controller")
    if any(getattr(current, key) != getattr(previous, key) for key in fields):
        raise ValueError("等待 Tag 期间任务、控制权或飞行配置改变")


class RouteTagUpload:
    """一次提交使用一次订阅，不复用上条航线或其他域的服务状态。"""

    def __init__(self, node, command: CommandRequest, source: str):
        from correction_interfaces.msg import CorrectionStatus
        from correction_interfaces.srv import ConfigureTags
        from correction_service import INTERFACE_VERSION as correction_version

        self.node = node
        self.command = command
        self.source = source
        self.version = correction_version
        self.tags = command.argument["route_tags"]
        self.deadline = time.monotonic() + _TIMEOUT
        self.status = None
        self.request = ConfigureTags.Request()
        self.future = None
        self.client = node.create_client(ConfigureTags, _SERVICE)
        try:
            # VOLATILE 只接受本次订阅后发布的状态，避免拿历史 revision 写入。
            self.subscription = node.create_subscription(CorrectionStatus, _STATUS, self._observe, 1)
        except Exception:
            node.destroy_client(self.client)
            raise

    def close(self) -> None:
        if self.future is not None and not self.future.done():
            self.future.cancel()
        self.node.destroy_subscription(self.subscription)
        self.node.destroy_client(self.client)

    def _observe(self, status) -> None:
        self.status = status
        self.received = time.monotonic()

    def _write(self, status) -> None:
        """沿用机载 FIRST/NEXT 判据，在替换缓存前拒绝滑窗中重复的标记。"""
        window = []
        for point in self.command.argument["waypoints"]:
            if not point.is_calibration:
                continue
            if not point.continue_window:
                window.clear()
            if point.calibration_tag_id in window:
                raise ValueError(f"Tag {point.calibration_tag_id} 已在沿用窗口内，请取消沿窗")
            window.append(point.calibration_tag_id)
            if len(window) > status.window_size:
                window.pop(0)
        request = self.request
        request.save = True
        request.source_id = self.source
        request.sequence = self.command.ticket
        request.expected_service_instance_id = status.service_instance_id
        request.expected_window_revision = status.window_revision
        request.csv = self.command.argument["tag_csv"]
        self.future = self.client.call_async(request)
        self.status = None

    def _verify(self, response, status) -> bool:
        """保存响应含服务实际加载的 CSV，另等状态话题确认实例、版本和完整 ID 集合。"""
        from correction_service.config import parse_tag_csv

        if not response.accepted:
            raise ValueError(response.message or "机载拒绝保存 Tag")
        if (response.service_instance_id != self.request.expected_service_instance_id
                or response.window_revision not in (self.request.expected_window_revision,
                                                    self.request.expected_window_revision + 1)):
            raise ValueError("Tag 保存回执的服务实例或版本不符")
        if status is None or status.window_revision < response.window_revision:
            return False
        if (status.window_revision != response.window_revision
                or sorted(status.configured_tag_ids) != sorted(self.tags)):
            raise ValueError("机载 Tag 状态和保存回执不一致")
        actual = parse_tag_csv(response.csv)
        if actual.keys() != self.tags.keys():
            raise ValueError("机载 Tag 回读 ID 不一致")
        for tag_id, expected in self.tags.items():
            tag = actual[tag_id]
            if ((tag.x, tag.y, tag.z, tag.size_m) != (expected.x, expected.y, expected.z, expected.size_m)
                    or not math.isclose(tag.yaw_rad, math.radians(expected.yaw_deg),
                                        rel_tol=1e-14, abs_tol=1e-14)):
                raise ValueError(f"机载 Tag {tag_id} 回读参数不一致")
        return True

    def poll(self, snapshot: VehicleSnapshot) -> bool:
        """每轮 ROS 事件循环推进一次，False 表示继续等，异常则终止此票据。"""
        _check_flight(self.command.argument["tag_snapshot"], snapshot)
        if time.monotonic() >= self.deadline:
            raise ValueError("等待机载 Tag 服务或生效确认超时")
        publishers = self.node.count_publishers(_STATUS)
        services = self.node.count_services(_SERVICE)
        if publishers > 1 or services > 1:
            raise ValueError("存在多个校准服务，无法确认目标飞机")
        if not publishers or not services or not self.client.service_is_ready():
            if self.future is not None:
                raise ValueError("机载校准服务离线")
            return False
        status = self.status
        if status is not None:
            if status.interface_version != self.version or time.monotonic() - self.received > 3.0:
                raise ValueError("校准服务版本不兼容或状态过期")
            if (not status.service_available or not status.service_instance_id or status.active
                    or status.automatic_owner or status.application_state == status.APPLICATION_UNKNOWN):
                raise ValueError("校准服务不可用、正忙或应用结果未知")
            # 保存会替换整张机载表，不能等到写完才检查已知的配置和协议问题。
            if not status.config_fingerprint or status.window_size <= 0:
                raise ValueError("校准服务缺少配置指纹或有效窗口大小")
            if self.command.argument.get("tag_search") and status.tag_search_protocol != TAG_SEARCH_PROTOCOL:
                raise ValueError("校准服务不支持本次航线的自动寻码协议")
            if self.future is not None and status.service_instance_id != self.request.expected_service_instance_id:
                raise ValueError("校准服务实例已改变")
        if self.future is None:
            if status is not None:
                self._write(status)
            return False
        if not self.future.done():
            return False
        return self._verify(self.future.result(), status)
