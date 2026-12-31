"""地面站 ROS 2 薄客户端：租约、命令协议、机载状态与结果桥接。"""

from __future__ import annotations

import os
import queue
import socket
import threading
import time
import uuid

from . import command_results
from .command_transport import (
    CommandEndpoints, CommandTransport, DispatchGuard, check_confirmed_navigation, check_waypoint_protocol,
)
from .config import (
    HARDWARE_DOMAIN_ID,
    INTERFACE_VERSION,
)
from .control_lease import ControlLease
from .event_log import EventLog
from .models import (
    AvoidanceBackendSnapshot,
    CommandRequest,
    CommandResult,
    FlightMode,
    MotionGuardMode,
    VideoCaptureEvent,
    VideoServiceSnapshot,
    VehicleSnapshot,
    WaypointFlightStrategy,
    WaypointReferenceGenerator,
    WaypointTrackingController,
)
from .route_tag_upload import route_tag_payload
from .ros_connection import RosConnection, _line_interfaces_compatible, _tag_search_interfaces_compatible
from .ros_session import RosSession
from .service_telemetry import BackendTelemetry, VideoTelemetry
from .vehicle_telemetry import StatusMonitor, VehicleTelemetry as _VehicleStateStore
from .waypoint_io import RouteTag
from .waypoint_submission import hardware_tag_error, validate_tag_search, validate_waypoint_task
# RViz 配置与仿真仍通过此入口引用预览话题、坐标系和变换。
from .waypoint_preview import (
    MAP_PREVIEW_FRAME_ID, PREVIEW_FRAME_ID, VEHICLE_POSE_TOPIC, WAYPOINT_MARKERS_TOPIC,
    WAYPOINT_PATH_TOPIC, WaypointPreview, task_waypoint_to_local,
)


class GroundStationRosController:
    """发送高层意图并提供只读预览，不创建任何 MAVROS setpoint 发布器。"""

    def __init__(
        self, source_id: str | None = None, event_log: EventLog | None = None
    ) -> None:
        """创建客户端身份、命令/结果队列与状态存储。"""
        default_source = (
            f"gcs-{socket.gethostname()}-{os.getpid()}-{uuid.uuid4().hex[:8]}"
        )
        self._source_id = source_id or os.environ.get(
            "GROUND_STATION_SOURCE_ID", default_source
        )
        self._events = event_log or EventLog()
        # 校准服务按来源独立去重，即使飞控来源由环境固定也不跨进程复用序号。
        self._tag_source = f"gcs-route-{uuid.uuid4().hex}"
        self._lease = ControlLease(self._source_id, self._events)
        self._state = _VehicleStateStore(self._source_id, self._lease.client_instance, self._lease.observe_grant)
        self._command_queue: queue.Queue[CommandRequest] = queue.Queue()
        self._preview = WaypointPreview(self._events)
        self._ticket_lock = threading.Lock()
        self._dispatch_guard: DispatchGuard | None = None
        self._next_ticket = 1
        self._command_results = command_results.CommandResults(self._events)
        self._video = VideoTelemetry(clock=time.monotonic)
        self._backend = BackendTelemetry(clock=time.monotonic)
        self._session = RosSession(
            self._source_id, self._events, lease=self._lease, state=self._state,
            video=self._video, backend=self._backend, preview=self._preview,
        )

    @property
    def source_id(self) -> str:
        """返回本次地面站进程的唯一控制来源标识。"""
        return self._source_id

    @property
    def client_instance(self) -> int:
        """同名地面站也须区分申请控制权的客户端实例。"""
        return self._lease.client_instance

    @property
    def event_log(self) -> EventLog:
        """返回 ROS 客户端与 GUI 共用的结构化日志总线。"""
        return self._events

    @property
    def ready(self) -> bool:
        """指示本地 ROS 2 客户端节点是否已创建。"""
        return self._session.ready

    @property
    def error(self) -> str | None:
        """返回客户端线程最后一次致命错误。"""
        return self._session.error

    @property
    def domain_id(self) -> int | None:
        """返回当前 ROS context 的 domain；未启动时返回 None。"""
        return self._session.domain_id

    @property
    def connection_generation(self) -> int:
        """同域重建也须使旧请求和模态确认失效。"""
        return self._session.generation

    @property
    def lease_generation(self) -> int:
        """输入时的机载授权代次，未持权时为零。"""
        return self._state.captured_grant()

    @property
    def discovery_range(self) -> str:
        """返回当前 ROS context 的发现范围。"""
        return self._session.discovery_range

    @property
    def lease_error(self) -> str:
        """返回最近一次控制权申请失败原因。"""
        return self._lease.error

    @property
    def control_enabled(self) -> bool:
        """指示客户端是否获准申请/续租；新客户端默认仅观察。"""
        return self._lease.enabled

    @property
    def active_mode(self) -> FlightMode:
        """返回机载服务报告的实际控制模式。"""
        return self.snapshot().active_mode

    @property
    def velocity(self) -> tuple[float, float, float, float]:
        """返回机载运动参考，而非地面站保存的持续控制状态。"""
        snapshot = self.snapshot()
        return (
            snapshot.target_vx,
            snapshot.target_vy,
            snapshot.target_vz,
            snapshot.target_yaw_rate,
        )

    def snapshot(self) -> VehicleSnapshot:
        """返回最新机载聚合状态。"""
        return self._state.snapshot()

    def command_context(self) -> tuple[VehicleSnapshot, int, int, int]:
        """同一份输入快照同时确定客户端、连接和有效持权代次。"""
        generation = self.connection_generation
        snapshot = self.snapshot()
        # 重连时先清空遥测再递增代次。跨过此边界的快照不能给旧输入授予新权限。
        granted = snapshot.control_authority and generation == self.connection_generation
        return snapshot, self.client_instance, generation, snapshot.lease_generation if granted else 0

    def status_observation(self) -> tuple[int, tuple[float, ...]]:
        """返回状态接收统计；读取本地内存，不产生任何 ROS 传输。"""
        return self._state.observation()

    def preview_samples(self, after: float) -> tuple[tuple[float, int, VehicleSnapshot], ...]:
        """供原生预览在绘制时读取接收时刻、源时间戳与不可变状态。"""
        return self._state.preview_samples(after)

    def video_snapshot(self) -> VideoServiceSnapshot:
        """返回视频服务状态和新鲜度。"""
        return self._video.snapshot()

    def avoidance_backend_snapshot(self) -> AvoidanceBackendSnapshot:
        """返回可选后端管理器的回读和可用性。"""
        return self._backend.snapshot()

    def video_capture_results_after(self, sequence: int) -> list[VideoCaptureEvent]:
        """按地面站本地序号增量返回截图完成事件。"""
        return self._video.captures_after(sequence)

    def start(
        self,
        timeout: float = 5.0,
        *,
        domain_id: int | None = None,
        discovery_range: str | None = None,
    ) -> None:
        """按指定传输隔离启动客户端；domain 变化时安全重建 ROS context。"""
        self._session.start(
            timeout, worker=self._spin, commands=self._command_queue, results=self._command_results,
            domain_id=domain_id, discovery_range=discovery_range,
        )

    def stop(self) -> None:
        """先释放控制租约，再关闭本地客户端。"""
        self._session.stop()

    def enable_control(self) -> None:
        """允许客户端自动申请控制租约。"""
        self._lease.enable()

    def enable_remote_logs(self) -> None:
        """在实机会话或通讯检测中接收远端 ROS 日志，不改变远端状态。"""
        self._session.enable_remote_logs()

    def disable_remote_logs(self) -> None:
        """停止把后续远端 ROS 日志写入 GUI 事件总线。"""
        self._session.disable_remote_logs()

    def release_control(self, timeout: float = 1.5) -> bool:
        """主动释放租约但保持状态订阅运行，实机进程不受影响。"""
        return self._lease.release(self._session.running, self.snapshot, timeout)

    def reset_controls(self) -> None:
        """请求机载端取消当前任务；实际安全状态仍由机载端裁决。"""
        self._enqueue("cancel")

    def adjust_velocity(
        self, vx: float, vy: float, vz: float, yaw_rate: float, *,
        confirmed_generation: int | None = None, confirmed_lease_generation: int | None = None,
    ) -> int:
        """发送一次有序速度增量意图，累加与限幅均在机载端执行。"""
        return self._enqueue(
            "motion", (vx, vy, vz, yaw_rate),
            connection_generation=confirmed_generation, lease_generation=confirmed_lease_generation,
        )

    def send_stick(
        self, axes, *, start: bool, sampled_at: float,
        confirmed_generation: int, confirmed_lease_generation: int,
    ) -> int:
        """双杆使用同一票，保留界面采样时间以拒绝排队过久的输入。"""
        return self._enqueue(
            "stick", (axes, start, sampled_at),
            connection_generation=confirmed_generation, lease_generation=confirmed_lease_generation,
        )

    def request_hover(
        self, *, confirmed_generation: int | None = None, confirmed_lease_generation: int | None = None,
    ) -> int:
        """请求机载端抓取当前位置并切换统一 PD+DOB 悬停。"""
        return self._enqueue(
            "hover", connection_generation=confirmed_generation, lease_generation=confirmed_lease_generation,
        )

    def request_takeoff(
        self, altitude: float, strategy: object = 0,
        reference_generator: object = 0, tracking_controller: object = 0,
        *, motion_guard: int = MotionGuardMode.MONITOR, confirmed_navigation: tuple[str, str] | None = None,
        confirmed_generation: int | None = None,
        confirmed_lease_generation: int | None = None,
    ) -> int:
        """请求起飞并原子提交本次飞行锁定的策略、跟踪和运动保护配置。"""
        # 快照读取和参数转换都可能跨越同域重连，不能在入队时重新认领旧意图。
        captured = self.connection_generation, self.lease_generation
        strategy_value = int(WaypointFlightStrategy(int(strategy)))
        generator_value = int(WaypointReferenceGenerator(int(reference_generator)))
        controller_value = int(WaypointTrackingController(int(tracking_controller)))
        if generator_value == WaypointReferenceGenerator.PLANNER_TRAJECTORY.value:
            raise ValueError("规划器带时间轨迹仅用于状态回读，不能作为起飞输入")
        snapshot = self.snapshot()
        check_confirmed_navigation(snapshot, confirmed_navigation)
        check_waypoint_protocol(snapshot, strategy_value, generator_value, controller_value, motion_guard)
        return self._enqueue(
            "takeoff",
            {
                "altitude": float(altitude), "strategy": strategy_value,
                "reference_generator": generator_value,
                "tracking_controller": controller_value,
                "motion_guard": int(motion_guard),
            },
            confirmed_navigation=confirmed_navigation, captured=captured,
            connection_generation=confirmed_generation, lease_generation=confirmed_lease_generation,
        )

    def request_reboot_fcu(
        self, *, confirmed_generation: int | None = None, confirmed_lease_generation: int | None = None,
    ) -> int:
        """请求机载未解锁重启事务；服务端复核落地和待机条件。"""
        return self._enqueue(
            "reboot_fcu", connection_generation=confirmed_generation, lease_generation=confirmed_lease_generation,
        )

    def request_navigation_mode(
        self, mode: str, *, confirmed_generation: int | None = None, confirmed_lease_generation: int | None = None,
    ) -> int:
        """Request an onboard ground-only restart into odom or map mode."""
        if mode not in {"odom", "map"}:
            raise ValueError("导航模式必须是 odom 或 map")
        return self._enqueue(
            "navigation_mode", mode, connection_generation=confirmed_generation,
            lease_generation=confirmed_lease_generation,
        )

    def request_avoidance_backend(self, backend: str) -> int:
        """异步选择可选规划后端；实际选择只由管理器状态回读确认。"""
        if backend not in {"cpu", "fpga"}:
            raise ValueError("避障后端必须是 cpu 或 fpga")
        return self._enqueue("avoidance_backend", backend)

    def request_land(
        self, *, confirmed_generation: int | None = None, confirmed_lease_generation: int | None = None,
    ) -> int:
        """请求机载端切换 LAND。"""
        return self._enqueue(
            "land", connection_generation=confirmed_generation, lease_generation=confirmed_lease_generation,
        )

    def request_set_rates(self) -> int:
        """请求机载 MAVROS 配置必要高频消息。"""
        return self._enqueue("set_rates")

    def request_clear_abnormal(
        self, *, confirmed_generation: int | None = None, confirmed_lease_generation: int | None = None,
    ) -> int:
        """在已降落且地面站确认入库后清除机载异常标志。"""
        return self._enqueue(
            "clear_abnormal", connection_generation=confirmed_generation, lease_generation=confirmed_lease_generation,
        )

    def request_waypoints(
        self,
        waypoints,
        strategy: int | object = 0,
        reference_generator: int | object = 0,
        tracking_controller: int | object = 0,
        photo_nos: object = (),
        *,
        motion_guard: int = MotionGuardMode.MONITOR,
        local_coordinates: bool = False,
        route_tags: dict[int, RouteTag] | None = None,
        tag_search: bool = False,
        confirmed_navigation: tuple[str, str] | None = None,
        confirmed_generation: int | None = None,
        confirmed_lease_generation: int | None = None,
    ) -> int:
        """上传航点和起飞时锁定的四项配置，由机载端复核一致性。"""
        # 同一次提交的航点、标记表和导航快照必须属于同一连接。
        captured = self.connection_generation, self.lease_generation
        strategy_value = int(WaypointFlightStrategy(int(strategy)))
        generator_value = int(WaypointReferenceGenerator(int(reference_generator)))
        controller_value = int(WaypointTrackingController(int(tracking_controller)))
        if generator_value == WaypointReferenceGenerator.PLANNER_TRAJECTORY.value:
            raise ValueError("规划器带时间轨迹仅用于状态回读，不能作为上传输入")
        records = tuple(waypoints)
        snapshot = self.snapshot()
        check_confirmed_navigation(snapshot, confirmed_navigation)
        points = validate_waypoint_task(
            records, coordinate_frame=snapshot.navigation_frame,
            strategy=strategy_value, local_coordinates=local_coordinates,
        )
        check_waypoint_protocol(snapshot, strategy_value, generator_value, controller_value, motion_guard)
        # 保留旧四项调用的队列载荷形状；传输层仍显式填写普通点默认值。
        waypoint_values = tuple(
            point[:4] if isinstance(record, (tuple, list)) and len(record) == 4 else point
            for record, point in zip(records, points, strict=True)
        )
        photo_no_values = tuple(str(value) for value in photo_nos)
        if photo_no_values and len(photo_no_values) != len(waypoint_values):
            raise ValueError("photoNo 数量必须与航点数量一致")
        tag_payload = {}
        search_enabled = validate_tag_search(snapshot, points, tag_search)
        # 旧校准服务可能回传字典范围外的缓存 ID，下发整表前也要核验。
        if self.domain_id == HARDWARE_DOMAIN_ID:
            for point in points:
                if point.is_calibration and (error := hardware_tag_error(point.calibration_tag_id)):
                    raise ValueError(error)
        if route_tags:
            tag_payload = route_tag_payload(
                points, route_tags, snapshot, hardware=self.domain_id == HARDWARE_DOMAIN_ID,
            )
        return self._enqueue(
            "waypoints",
            {
                "waypoints": points if tag_payload else waypoint_values,
                "strategy": strategy_value,
                "reference_generator": generator_value,
                "tracking_controller": controller_value,
                "motion_guard": int(motion_guard),
                "photo_nos": photo_no_values,
                "coordinate_frame": snapshot.navigation_frame,
                "local_coordinates": bool(local_coordinates),
                "tag_search": search_enabled,
                **tag_payload,
            },
            confirmed_navigation=confirmed_navigation, captured=captured,
            connection_generation=confirmed_generation, lease_generation=confirmed_lease_generation,
        )

    def publish_waypoint_preview(self, waypoints) -> bool:
        """只投递本地显示请求，不申请租约或发送飞行命令。"""
        return self._preview.submit(waypoints, self._session.preview_ready)

    def request_set_gp_origin(
        self, latitude: float, longitude: float, altitude: float
    ) -> int:
        """请求机载端向其本机 MAVROS 发布 GPS 原点。"""
        return self._enqueue("set_gp_origin", (latitude, longitude, altitude))

    def guard_dispatch(self, owner_closed) -> DispatchGuard:
        """隔离工作进程启动前绑定控制端；实机和自动实验无需安装。"""
        with self._ticket_lock:
            if self._session.running or self.domain_id == HARDWARE_DOMAIN_ID:
                raise RuntimeError("只能在隔离控制客户端启动前绑定控制端")
            self._command_results.keep_until_read()
            self._dispatch_guard = DispatchGuard(
                self._command_queue, self._command_results, self._ticket_lock, owner_closed,
            )
            return self._dispatch_guard

    def _enqueue(
        self, name: str, argument=None, *, confirmed_navigation: tuple[str, str] | None = None,
        connection_generation: int | None = None, lease_generation: int | None = None,
        captured: tuple[int, int] | None = None,
    ) -> int:
        """为所有高层输入分配同一单调序号并投递给 ROS 线程。"""
        confirmed = connection_generation is not None or lease_generation is not None
        if confirmed:
            if connection_generation is None or not lease_generation:
                raise ValueError("缺少确认时的连接或持权代次")
            generation, grant = connection_generation, lease_generation
        else:
            generation, grant = captured or (self.connection_generation, self.lease_generation)
        with self._ticket_lock:
            # 关闭后仅允许工作进程收尾时重新请求的保护降落，不能沿用旧界面确认。
            if (self._dispatch_guard and self._dispatch_guard.stopped and self.domain_id != HARDWARE_DOMAIN_ID
                    and (confirmed or name != "land")):
                raise ValueError("隔离控制会话已停止")
            # 入队时拒绝已过期的确认，排队后仍由传输层持原代次再次核对。
            if confirmed:
                _, _, current, active = self.command_context()
                if generation != current or grant != active:
                    raise ValueError("连接或持权代次已改变，请重新提交")
            ticket = self._next_ticket
            self._next_ticket += 1
            # 环境维护线程和界面可同时提交，取号和投递必须使用同一顺序。
            self._command_queue.put(CommandRequest(
                ticket, name, argument, confirmed_navigation,
                connection_generation=generation, queued_at=time.monotonic(),
                lease_generation=grant,
            ))
        self._events.debug("command", f"命令已排队：{name} (ticket={ticket})")
        return ticket

    def results_after(self, sequence: int) -> list[CommandResult]:
        """返回指定本地结果序号之后的增量事件。"""
        return self._command_results.results_after(sequence)

    def wait_for_result(
        self, ticket: int, timeout: float, require_final: bool = True
    ) -> CommandResult | None:
        """供初始化流程与 CLI 等待机载命令的终态或进度。"""
        return self._command_results.wait_for_result(ticket, timeout, require_final)

    def _command_transport(self, endpoints: CommandEndpoints) -> CommandTransport:
        """新连接只复用客户端的队列、序号和结果，不继承在途请求。"""
        return CommandTransport(
            endpoints, source_id=self._source_id, tag_source=self._tag_source,
            connection_generation=self.connection_generation,
            hardware=self.domain_id == HARDWARE_DOMAIN_ID, commands=self._command_queue,
            results=self._command_results, events=self._events, lease=self._lease,
            read_snapshot=self._state.snapshot, read_backend=self._backend.snapshot,
            guard=self._dispatch_guard if self.domain_id != HARDWARE_DOMAIN_ID else None,
        )

    def _spin(self, domain_id: int) -> None:
        """在独立 ROS context 中处理租约、服务 future 和状态订阅。"""
        link = RosConnection(self._events)
        transport = None
        hardware = domain_id == HARDWARE_DOMAIN_ID
        preview = self._preview
        ready = self._session.preview_ready
        # 预览发布者在本连接内懒创建，纯通讯检测不发布任何可视化消息。
        publishers = None

        def observe(snapshot, message):
            preview.observe(snapshot, message, publishers, hardware=hardware, ready=ready)

        try:
            commands, lease = link.open(
                domain_id, hardware=hardware, source_id=self._source_id,
                telemetry=self._state, video=self._video, backend=self._backend,
                results=self._command_results, after_status=observe,
            )
            transport = self._command_transport(commands)
            update_lease = self._lease.bind(lease, self._state.snapshot)
            self._session.mark_ready()
            monitor = StatusMonitor(self._state, self._events)
            while self._session.running and link.ok():
                link.spin_once(self._session.remote_logs_enabled, self._session.ingest_remote_rosout)
                backend = commands.backend
                self._backend.observe_service(backend.client.service_is_ready if backend is not None else None)
                monitor.observe_publishers(link.status_publishers())
                transport.poll_services()
                update_lease()
                transport.send_one()
                publishers = preview.send_one(commands.node, self._state.snapshot, publishers)

            self._lease.notify_context_exit()
        except Exception as exc:
            import traceback

            self._session.report_failure(exc)
            print(f"[GS] ROS2 客户端线程异常: {exc}", flush=True)
            traceback.print_exc()
        finally:
            self._session.worker_finished()
            if transport is not None:
                transport.disconnect()
            link.close()
