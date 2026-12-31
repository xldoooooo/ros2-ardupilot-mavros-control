"""当前 ROS 连接的命令发送器。每轮最多发送一票，在途服务与 Tag 不跨连接复用。"""

from __future__ import annotations

import math
import queue
import time
from collections import defaultdict, deque
from collections.abc import Callable
from dataclasses import dataclass
from statistics import median

from . import command_codec, command_results
from .config import INTERFACE_VERSION
from .control_lease import ControlLease
from .event_log import EventLog
from .flight_checks import flight_checks
from .models import (
    AvoidanceBackendSnapshot, CommandRequest, FlightMode, VehicleSnapshot, WaypointFlightStrategy, motion_guard_error,
)
from .route_tag_upload import RouteTagTransfer
from .waypoint_submission import path_follow_error

# 每种命令仅留最近一窗，避免高频运动挤掉 LAND 和人工接管样本。
_WAIT_WINDOW = 512


@dataclass(frozen=True)
class ServiceEndpoint:
    """一项 ROS 服务和对应请求构造器，由建连处配对。"""
    client: object
    request_type: Callable


@dataclass(frozen=True)
class CommandEndpoints:
    """只读发送端。服务、发布者不保存业务状态，缺省端点供单通道测试使用。"""
    node: object
    flight: ServiceEndpoint | None = None
    waypoints: ServiceEndpoint | None = None
    origin: ServiceEndpoint | None = None
    navigation: ServiceEndpoint | None = None
    backend: ServiceEndpoint | None = None
    motion_publisher: object | None = None
    motion_type: Callable | None = None
    waypoint_type: Callable | None = None
    stick_publisher: object | None = None
    stick_type: Callable | None = None

    def stamp(self):
        """实际装配消息时才取发送戳。"""
        return self.node.get_clock().now().to_msg()


def check_confirmed_navigation(snapshot: VehicleSnapshot, expected: tuple[str, str] | None) -> None:
    """界面确认后到实际发送之间，不能把旧坐标送入新地图。"""
    if expected is not None and expected != (snapshot.navigation_frame, snapshot.navigation_map):
        raise ValueError("导航坐标系或地图已改变，请重新确认")


def check_waypoint_protocol(
    snapshot: VehicleSnapshot, strategy: int, generator: int, controller: int, motion_guard: int,
) -> None:
    """提交和实际发送均复核路径跟随、巡线能力与运动保护模式。"""
    if reason := path_follow_error(snapshot, strategy, generator, controller):
        raise ValueError(reason)
    if reason := motion_guard_error(strategy, motion_guard, snapshot):
        raise ValueError(reason)
    if strategy == WaypointFlightStrategy.LINE_FOLLOW:
        reason = snapshot.strategy_error(WaypointFlightStrategy.LINE_FOLLOW)
        if reason:
            raise ValueError(reason)


def _blocked(snapshot: VehicleSnapshot, lease: ControlLease) -> str:
    """保持离线、冲突、协议、显式会话、持权的拒绝顺序。"""
    if not snapshot.onboard_available:
        return "机载控制服务不可用"
    if snapshot.endpoint_conflict:
        return "检测到多个机载状态发布者，拒绝发送任何命令"
    if snapshot.interface_version != INTERFACE_VERSION:
        return f"接口版本不兼容：期望 {INTERFACE_VERSION}，收到 {snapshot.interface_version or '--'}"
    if not lease.enabled:
        return "客户端尚未启用控制会话"
    if not snapshot.control_authority or not snapshot.lease_generation:
        return f"地面站未持有控制权（当前持有者: {snapshot.lease_owner or '无'}）"
    return ""


class DispatchGuard:
    """隔离会话专用。取件、撤销和实际投递与控制器取号共用一把锁，耗时组包留在锁外。"""

    def __init__(self, commands, results, lock, owner_closed: Callable[[], bool]):
        self._commands, self._results, self._lock = commands, results, lock
        self._owner_closed = owner_closed
        self._assembling: CommandRequest | None = None

    @property
    def stopped(self) -> bool:
        return self._owner_closed is None

    def take(self) -> CommandRequest:
        """单一 ROS 线程每次只会在组装一票。"""
        with self._lock:
            self._assembling = None
            self._assembling = self._commands.get_nowait()
            return self._assembling

    def revoke(self, names: tuple[str, ...] | None = None) -> None:
        """接管只撤销指定类型；停止时收回全部旧票，不碰已交给 ROS 的命令。"""
        cancelled = []
        with self._lock:
            if self.stopped:
                return
            if names is None:
                self._owner_closed = None
            if self._assembling and (names is None or self._assembling.name in names):
                cancelled.append(self._assembling)
                self._assembling = None
            # 重连也可能清队列，不依赖 qsize。接管时保留的票按原次序回队。
            retained = []
            while True:
                try:
                    command = self._commands.get_nowait()
                except queue.Empty:
                    break
                self._commands.task_done()
                if names is None or command.name in names:
                    cancelled.append(command)
                else:
                    retained.append(command)
            for command in retained:
                self._commands.put(command)
        reason = "隔离会话已停止，命令未发送" if names is None else "已收到接管指令，旧命令未发送"
        for command in cancelled:
            self._results.record(command.ticket, command.name, False, reason)

    def deliver(self, command: CommandRequest, send: Callable[[], None]) -> None:
        """即便任务线程还未读取 STOP，写端关闭也能在 ROS 调用前阻止发送。"""
        with self._lock:
            if self._assembling is not command:
                return
            self._assembling = None
            if self._owner_closed and self._owner_closed():
                self._results.record(command.ticket, command.name, False, "隔离控制端已断开，命令未发送")
                return
            send()


class CommandTransport:
    """只在当前 executor 上轮询。跨连接的队列、授权与结果仍由客户端独占。"""

    def __init__(
        self, endpoints: CommandEndpoints, *, source_id: str, tag_source: str, hardware: bool,
        commands: queue.Queue[CommandRequest], results: command_results.CommandResults,
        events: EventLog, lease: ControlLease, read_snapshot: Callable[[], VehicleSnapshot],
        read_backend: Callable[[], AvoidanceBackendSnapshot],
        connection_generation: int = 0, guard: DispatchGuard | None = None,
    ):
        """每个发送器只处理所属连接的请求。"""
        self._ports = endpoints
        self._connection_generation = connection_generation
        self._source_id = source_id
        self._hardware = hardware
        self._commands = commands
        self._guard = guard
        self._events = events
        self._queue_waits: dict[str, deque[float]] = defaultdict(lambda: deque(maxlen=_WAIT_WINDOW))
        self._results = results
        self._lease = lease
        self._read_snapshot = read_snapshot
        self._read_backend = read_backend
        self._pending: command_results.PendingServices = {}
        self._stick_deadlines: deque[tuple[int, float]] = deque()
        self._tags = RouteTagTransfer(endpoints.node, tag_source, events, results)

    def pending_deadlines(self) -> dict[int, float | None]:
        """只读诊断中已提示超时的票保留至真实回执或断开，截止时间置空。"""
        return {ticket: deadline for ticket, (_, _, deadline) in self._pending.items()}

    @property
    def uploading_tags(self) -> bool:
        return self._tags.active

    def disconnect(self) -> None:
        """断开只终结等待中的 Tag，不为未决服务捏造机载结论。"""
        self._tags.disconnect()
        self._pending.clear()
        self._results.disconnect()
        # 仅在断开时排序和写日志，正常发送热路径只入样本。
        for name, waits in self._queue_waits.items():
            ordered = sorted(waits)
            p95 = ordered[math.ceil(.95 * len(ordered)) - 1]
            self._events.info(
                "command", f"本地排队(ms) {name} n={len(ordered)} "
                f"p50={median(ordered):.3f} p95={p95:.3f} max={ordered[-1]:.3f}",
            )
        self._queue_waits.clear()

    def poll_services(self) -> None:
        """服务回执与先到的话题按票合并。"""
        self._results.poll_services(self._pending)
        # 高频输入不能无限积压未决票。已收到机载终态的票会被 service_result 忽略。
        while self._stick_deadlines and self._stick_deadlines[0][1] <= time.monotonic():
            ticket, _ = self._stick_deadlines.popleft()
            self._results.service_result(ticket, "stick", False, "摇杆未收到机载回执，请重新启用", final=True)

    def send_one(self) -> None:
        """新命令先抢占正在核对的 Tag，发送前始终重读权威快照。"""
        try:
            command = self._guard.take() if self._guard else self._commands.get_nowait()
        except queue.Empty:
            command = None
        if command is not None and command.connection_generation != self._connection_generation:
            # 旧票不能抢占当前连接的 Tag 核验。
            self._results.record(command.ticket, command.name, False, "ROS 传输环境已切换，旧命令已取消")
            command = None
        if command is not None and command.queued_at is not None:
            # 只在第一次取件时计时，后续 Tag 核验和服务等待各有独立时钟。
            self._queue_waits[command.name].append((time.monotonic() - command.queued_at) * 1000)
        verified = False
        if self._tags.active:
            # 不能让前一持权期的迟到命令抢占新航线。
            if command is not None and command.lease_generation != self._read_snapshot().lease_generation:
                self._results.record(command.ticket, command.name, False, "持权代次已改变，旧命令已取消")
                command = None
            command, verified = self._tags.next_command(
                command, hardware=self._hardware, enabled=self._lease.enabled,
                waypoint_client=self._ports.waypoints.client, read_snapshot=self._read_snapshot,
            )
        if command is None:
            return

        snapshot = self._read_snapshot()
        if reason := _blocked(snapshot, self._lease):
            self._results.record(command.ticket, command.name, False, reason)
            return
        if command.lease_generation != snapshot.lease_generation:
            self._results.record(command.ticket, command.name, False, "持权代次已改变，旧命令已取消")
            return
        try:
            self._send(command, snapshot, verified)
        except Exception as exc:
            self._results.record(command.ticket, command.name, False, f"发送 {command.name} 失败: {exc}")

    def _send(self, command: CommandRequest, snapshot: VehicleSnapshot, tags_verified: bool) -> None:
        """按独立协议通道检查可用性并装配消息，只有真正提交后才计服务超时。"""
        ports = self._ports
        check_confirmed_navigation(snapshot, command.confirmed_navigation)
        if command.name in {"takeoff", "waypoints"}:
            payload = command.argument
            settings = payload if isinstance(payload, dict) else {}
            strategy = int(settings.get("strategy", 0))
            check_waypoint_protocol(
                snapshot, strategy, int(settings.get("reference_generator", 0)),
                int(settings.get("tracking_controller", 0)), settings.get("motion_guard", 0),
            )
            if self._hardware and command.name == "takeoff":
                # 兼容单高度请求，确认和排队期间都可能收到新遥测。
                altitude = payload["altitude"] if isinstance(payload, dict) else payload
                checks = flight_checks(
                    snapshot, hardware=True, strategy=WaypointFlightStrategy(strategy),
                    altitude=float(altitude),
                )
                for item in checks:
                    if item.reason:
                        raise ValueError(item.reason)
            if strategy == WaypointFlightStrategy.LINE_FOLLOW and not all(
                port.client.service_is_ready() for port in (ports.flight, ports.waypoints)
            ):
                raise RuntimeError("巡线需要机载飞行命令和航点服务均已就绪")
        if command.name == "stick":
            if (not snapshot.stick_available or ports.stick_publisher is None
                    or ports.stick_publisher.get_subscription_count() != 1):
                raise ValueError("未发现唯一的机载摇杆接收端")
            if not snapshot.armed or snapshot.active_mode not in (FlightMode.HOVER, FlightMode.KEYBOARD, FlightMode.WAYPOINT):
                raise ValueError("当前飞行模式不允许摇杆操纵")
            age = time.monotonic() - command.argument[2]
            if not 0 <= age < ports.stick_type.TIMEOUT_MS / 1000:
                raise ValueError("摇杆输入已过期")
            message = command_codec.stick_intent(ports.stick_type, command, self._source_id, ports.stamp)
            self._deliver(command, ports.stick_publisher.publish, message)
            return
        if command.name == "motion":
            message = command_codec.motion_intent(ports.motion_type, command, self._source_id, ports.stamp)
            self._deliver(command, ports.motion_publisher.publish, message)
            return

        if command.name == "avoidance_backend":
            port = ports.backend
            self._check_backend(snapshot, command.argument)
            request = command_codec.backend_request(port.request_type, command)
        elif command.name == "navigation_mode":
            port = ports.navigation
            if not port.client.service_is_ready():
                raise RuntimeError("机载导航切换服务不可用")
            request = command_codec.navigation_request(port.request_type, command, self._source_id, ports.stamp)
        elif command.name == "waypoints":
            port = ports.waypoints
            request = self._waypoints(command, snapshot, tags_verified)
            if request is None:
                return
        elif command.name == "set_gp_origin":
            port = ports.origin
            if not port.client.service_is_ready():
                raise RuntimeError("机载 GPS 原点服务不可用")
            request = command_codec.origin_request(port.request_type, command, self._source_id, ports.stamp)
        else:
            port = ports.flight
            if not port.client.service_is_ready():
                raise RuntimeError("机载飞行命令服务不可用")
            request = command_codec.flight_request(port.request_type, command, self._source_id, ports.stamp)

        # 组装期间也可能收到 LAND 或断开，必须在实际发送前复查。
        if tags_verified and (not self._commands.empty() or not self._lease.enabled):
            raise RuntimeError("Tag 已保存，收到接管或断开请求，航点未发送")
        self._deliver(command, port.client.call_async, request)

    def _deliver(self, command: CommandRequest, transmit: Callable, request) -> None:
        """真实发布和服务调用共用提交边界，只有隔离手动会话安装撤销规则。"""
        def send():
            self._results.submitted(command, self._source_id)
            future = transmit(request)
            if command.name == "stick":
                self._stick_deadlines.append((command.ticket, time.monotonic() + 1.0))
            elif command.name == "motion":
                self._results.record(command.ticket, command.name, True, "运动意图已发送，等待机载确认", final=False)
            else:
                command_results.track_service(self._pending, command, future)

        if self._guard:
            self._guard.deliver(command, send)
        else:
            send()

    def _check_backend(self, snapshot: VehicleSnapshot, choice: str) -> None:
        if (snapshot.armed or not snapshot.on_ground or snapshot.reboot_in_progress
                or snapshot.controller_active or snapshot.active_mode is not FlightMode.IDLE
                or snapshot.waypoint_count != 0):
            raise RuntimeError("只能在落地、未解锁且无任务时切换避障后端")
        backend = self._read_backend()
        if not backend.manager_available:
            raise RuntimeError(backend.error or "可选后端管理器不可用")
        if choice == "fpga" and not backend.available:
            raise RuntimeError(backend.error or "FPGA 模块未安装或配置不可用")
        if self._ports.backend is None or not self._ports.backend.client.service_is_ready():
            raise RuntimeError("可选后端切换服务不可用")

    def _waypoints(self, command: CommandRequest, snapshot: VehicleSnapshot, tags_verified: bool):
        """有 Tag 时先等缓存核对；消息装配期间仍允许接管和断开。"""
        port = self._ports.waypoints
        if not port.client.service_is_ready():
            raise RuntimeError("机载航点服务不可用")
        payload = command.argument
        search_enabled = isinstance(payload, dict) and payload.get("tag_search", False)
        if search_enabled and (reason := snapshot.tag_search_error()):
            raise ValueError(reason)
        if isinstance(payload, dict) and payload.get("route_tags") and not tags_verified:
            self._tags.start(command)
            return None
        return command_codec.waypoint_request(
            port.request_type, self._ports.waypoint_type, command, self._source_id,
            self._ports.stamp, search_enabled=search_enabled,
        )
