"""地面站 ROS 2 薄客户端：租约、命令协议、机载状态与结果桥接。"""

from __future__ import annotations

import os
import queue
import socket
import threading
import time
import uuid

from . import command_results
from .command_transport import CommandEndpoints, CommandTransport, ServiceEndpoint, check_line_protocol
from .config import (
    HARDWARE_DOMAIN_ID,
    INTERFACE_PREFIX,
    INTERFACE_VERSION,
    LINE_FOLLOW_PROTOCOL,
    MAX_WAYPOINT_COUNT,
    TAG_SEARCH_PROTOCOL,
)
from .control_lease import ControlLease, new_lease_state
from .event_log import EventLog
from .models import (
    AvoidanceBackendSnapshot,
    CalibrationConfig,
    CommandRequest,
    CommandResult,
    FlightMode,
    VideoCaptureEvent,
    VideoServiceSnapshot,
    VehicleSnapshot,
    WaypointFlightStrategy,
    WaypointReferenceGenerator,
    WaypointTrackingController,
)
from .route_tag_upload import route_tag_payload
from .ros_session import RosSession
from .service_telemetry import BackendTelemetry, VideoTelemetry
from .vehicle_telemetry import StatusMonitor, VehicleTelemetry as _VehicleStateStore
from .waypoint_io import RouteTag, WaypointCollection, normalize_waypoint
from .waypoint_preview import (
    MAP_PREVIEW_FRAME_ID, PREVIEW_FRAME_ID, VEHICLE_POSE_TOPIC, WAYPOINT_MARKERS_TOPIC,
    WAYPOINT_PATH_TOPIC, WaypointPreview, task_waypoint_to_local,
)


def _line_interfaces_compatible(status_type, flight_type, waypoints_type) -> bool:
    """核对实际加载的 ROS 生成类，排除同值私有枚举、旧消息或混用的服务。"""
    for message_type in (status_type, flight_type.Request, waypoints_type.Request):
        fields = getattr(message_type, "get_fields_and_field_types", dict)()
        if (
            getattr(message_type, "STRATEGY_LINE_FOLLOW", None) != WaypointFlightStrategy.LINE_FOLLOW
            or getattr(message_type, "LINE_FOLLOW_PROTOCOL", None) != LINE_FOLLOW_PROTOCOL
            or fields.get("flight_strategy") != "uint8"
            or fields.get("line_follow_protocol") != "uint8"
        ):
            return False
    return status_type.get_fields_and_field_types().get("line_follow_detail") == "string"


def _tag_search_interfaces_compatible(status_type, waypoints_type) -> bool:
    """检查本地生成类，拒绝只带同名开关、无法回读运动状态的旧接口。"""
    for message_type in (status_type, waypoints_type.Request):
        fields = getattr(message_type, "get_fields_and_field_types", dict)()
        if (getattr(message_type, "TAG_SEARCH_PROTOCOL", None) != TAG_SEARCH_PROTOCOL
                or fields.get("tag_search_protocol") != "uint8"):
            return False
    required = {
        "tag_search_id": "int32", "tag_search_seen": "boolean", "tag_search_phase": "string",
        "tag_search_offset_m": "double", "tag_search_limit_m": "double", "tag_search_detail": "string",
    }
    return required.items() <= status_type.get_fields_and_field_types().items()


def validate_tag_search(snapshot: VehicleSnapshot, points: WaypointCollection, requested: bool) -> bool:
    """只对本次执行列表中启用的校准点求证寻码能力。"""
    if not requested or not any(point.is_calibration for point in points):
        return False
    if requested is not True:
        raise ValueError("自动寻码必须明确选择开启或关闭")
    if reason := snapshot.tag_search_error():
        raise ValueError(reason)
    return True


def validate_waypoint_task(
    waypoints, *, coordinate_frame: str, strategy: object, local_coordinates: bool = False,
) -> WaypointCollection:
    """校验地面提交字段与已知支持范围；Tag 配置/滑窗由机载端权威复核。"""
    points = []
    for index, point in enumerate(waypoints, start=1):
        try:
            points.append(normalize_waypoint(point))
        except ValueError as exc:
            raise ValueError(f"航点 #{index}：{exc}") from exc
    if not 1 <= len(points) <= MAX_WAYPOINT_COUNT:
        raise ValueError(f"航点数量必须为 1 到 {MAX_WAYPOINT_COUNT}")
    # TODO(task12-map-avoidance): 校准暂不支持 map、自主避障或 FCU local 输入。
    if any(point.is_calibration for point in points) and (
        coordinate_frame != "odom"
        or local_coordinates
        or int(strategy) not in (
            WaypointFlightStrategy.STRAIGHT, WaypointFlightStrategy.HOVER_ON_OBSTACLE,
            WaypointFlightStrategy.LINE_FOLLOW,
        )
    ):
        raise ValueError("校准点仅支持 odom 绝对坐标＋直线/遇障悬停/巡线，不支持 map、自主避障或 local_coordinates")
    return tuple(points)


_BACKEND_STATUS_TOPIC = "/avoidance/backend/status"
_BACKEND_SELECT_SERVICE = "/avoidance/backend/select"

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
        self._state = _VehicleStateStore(self._source_id)
        # 校准服务按来源独立去重，即使飞控来源由环境固定也不跨进程复用序号。
        self._tag_source = f"gcs-route-{uuid.uuid4().hex}"
        self._lease = ControlLease(self._source_id, self._events)
        self._command_queue: queue.Queue[CommandRequest] = queue.Queue()
        self._preview = WaypointPreview(self._events)
        self._ticket_lock = threading.Lock()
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

    def mark_environment_stopped(self) -> None:
        """本地仿真被终止后立刻丢弃其旧状态。"""
        self._state.mark_disconnected()

    def reset_controls(self) -> None:
        """请求机载端取消当前任务；实际安全状态仍由机载端裁决。"""
        self._enqueue("cancel")

    def adjust_velocity(
        self, vx: float, vy: float, vz: float, yaw_rate: float
    ) -> int:
        """发送一次有序速度增量意图，累加与限幅均在机载端执行。"""
        return self._enqueue("motion", (vx, vy, vz, yaw_rate))

    def request_hover(self) -> int:
        """请求机载端抓取当前位置并切换统一 PD+DOB 悬停。"""
        return self._enqueue("hover")

    def request_takeoff(
        self, altitude: float, strategy: object = 0,
        reference_generator: object = 0, tracking_controller: object = 0,
    ) -> int:
        """请求起飞并原子提交本次飞行锁定的策略及跟踪配置。"""
        strategy_value = int(WaypointFlightStrategy(int(strategy)))
        generator_value = int(WaypointReferenceGenerator(int(reference_generator)))
        controller_value = int(WaypointTrackingController(int(tracking_controller)))
        if generator_value == WaypointReferenceGenerator.PLANNER_TRAJECTORY.value:
            raise ValueError("规划器带时间轨迹仅用于状态回读，不能作为起飞输入")
        check_line_protocol(self.snapshot(), strategy_value)
        return self._enqueue("takeoff", {
            "altitude": float(altitude), "strategy": strategy_value,
            "reference_generator": generator_value,
            "tracking_controller": controller_value,
        })

    def request_reboot_fcu(self) -> int:
        """请求机载未解锁重启事务；服务端复核落地和待机条件。"""
        return self._enqueue("reboot_fcu")

    def request_navigation_mode(self, mode: str) -> int:
        """Request an onboard ground-only restart into odom or map mode."""
        if mode not in {"odom", "map"}:
            raise ValueError("导航模式必须是 odom 或 map")
        return self._enqueue("navigation_mode", mode)

    def request_avoidance_backend(self, backend: str) -> int:
        """异步选择可选规划后端；实际选择只由管理器状态回读确认。"""
        if backend not in {"cpu", "fpga"}:
            raise ValueError("避障后端必须是 cpu 或 fpga")
        return self._enqueue("avoidance_backend", backend)

    def request_land(self) -> int:
        """请求机载端切换 LAND。"""
        return self._enqueue("land")

    def request_set_rates(self) -> int:
        """请求机载 MAVROS 配置必要高频消息。"""
        return self._enqueue("set_rates")

    def request_clear_abnormal(self) -> int:
        """在已降落且地面站确认入库后清除机载异常标志。"""
        return self._enqueue("clear_abnormal")

    def request_waypoints(
        self,
        waypoints,
        strategy: int | object = 0,
        reference_generator: int | object = 0,
        tracking_controller: int | object = 0,
        photo_nos: object = (),
        *,
        local_coordinates: bool = False,
        route_tags: dict[int, RouteTag] | None = None,
        tag_search: bool = False,
    ) -> int:
        """上传航点和起飞时锁定的三项配置，由机载端复核一致性。"""
        strategy_value = int(WaypointFlightStrategy(int(strategy)))
        generator_value = int(WaypointReferenceGenerator(int(reference_generator)))
        controller_value = int(WaypointTrackingController(int(tracking_controller)))
        if generator_value == WaypointReferenceGenerator.PLANNER_TRAJECTORY.value:
            raise ValueError("规划器带时间轨迹仅用于状态回读，不能作为上传输入")
        records = tuple(waypoints)
        snapshot = self.snapshot()
        points = validate_waypoint_task(
            records, coordinate_frame=snapshot.navigation_frame,
            strategy=strategy_value, local_coordinates=local_coordinates,
        )
        check_line_protocol(snapshot, strategy_value)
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
                "photo_nos": photo_no_values,
                "coordinate_frame": snapshot.navigation_frame,
                "local_coordinates": bool(local_coordinates),
                "tag_search": search_enabled,
                **tag_payload,
            },
        )

    def publish_waypoint_preview(self, waypoints) -> bool:
        """只投递本地显示请求，不申请租约或发送飞行命令。"""
        return self._preview.submit(waypoints, self._session.preview_ready)

    def request_set_gp_origin(
        self, latitude: float, longitude: float, altitude: float
    ) -> int:
        """请求机载端向其本机 MAVROS 发布 GPS 原点。"""
        return self._enqueue("set_gp_origin", (latitude, longitude, altitude))

    def _enqueue(self, name: str, argument=None) -> int:
        """为所有高层输入分配同一单调序号并投递给 ROS 线程。"""
        with self._ticket_lock:
            ticket = self._next_ticket
            self._next_ticket += 1
        self._command_queue.put(CommandRequest(ticket, name, argument))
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
            hardware=self.domain_id == HARDWARE_DOMAIN_ID, commands=self._command_queue,
            results=self._command_results, events=self._events, lease=self._lease,
            read_snapshot=self._state.snapshot, read_backend=self._backend.snapshot,
        )

    def _spin(self, domain_id: int) -> None:
        """在独立 ROS context 中处理租约、服务 future 和状态订阅。"""
        context = None
        node = None
        executor = None
        transport = None
        try:
            import rclpy
            from guided_interfaces.msg import (
                CommandResult as RemoteCommandResult,
                ControlHeartbeat,
                ControlStatus,
                MotionIntent,
                VideoCaptureResult,
                VideoStatus,
                Waypoint,
            )
            from guided_interfaces.srv import (
                AcquireControl,
                ExecuteWaypoints,
                FlightCommand,
                SetGpsOrigin,
                SetNavigationMode,
            )
            from rcl_interfaces.msg import Log as RosLog
            from rclpy.executors import SingleThreadedExecutor

            context = rclpy.Context()
            rclpy.init(
                args=["--ros-args", "--log-level", "warn"],
                context=context,
                domain_id=domain_id,
                signal_handler_options=rclpy.SignalHandlerOptions.NO,
            )
            node = rclpy.create_node(
                "ground_station_client", context=context
            )
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)

            # 心跳只取最新值，避免可靠传输等待缺包时阻塞续租。
            heartbeat_publisher = node.create_publisher(
                ControlHeartbeat, f"{INTERFACE_PREFIX}/heartbeat",
                rclpy.qos.QoSProfile(
                    depth=1,
                    reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
                ),
            )
            motion_publisher = node.create_publisher(
                MotionIntent, f"{INTERFACE_PREFIX}/motion_intent", 20
            )
            # 预览发布者按首次点击懒创建；纯 Wi-Fi 通讯检测保持零可视化数据发送。
            preview_publishers = None
            clients = {
                "navigation_mode": node.create_client(
                    SetNavigationMode, f"{INTERFACE_PREFIX}/set_navigation_mode"
                ),
                "lease": node.create_client(
                    AcquireControl, f"{INTERFACE_PREFIX}/acquire_control"
                ),
                "flight": node.create_client(
                    FlightCommand, f"{INTERFACE_PREFIX}/flight_command"
                ),
                "waypoints": node.create_client(
                    ExecuteWaypoints, f"{INTERFACE_PREFIX}/execute_waypoints"
                ),
                "origin": node.create_client(
                    SetGpsOrigin, f"{INTERFACE_PREFIX}/set_gps_origin"
                ),
            }
            backend_entities = self._create_avoidance_backend_entities(node, rclpy)
            if backend_entities:
                clients["avoidance_backend"] = backend_entities["client"]

            line_interfaces_valid = _line_interfaces_compatible(ControlStatus, FlightCommand, ExecuteWaypoints)
            tag_search_valid = _tag_search_interfaces_compatible(ControlStatus, ExecuteWaypoints)

            def status_callback(message: ControlStatus) -> None:
                self._state.update(message, line_interfaces_valid=line_interfaces_valid,
                                   tag_search_valid=tag_search_valid)
                self._preview.observe(
                    self.snapshot(), message, preview_publishers,
                    hardware=self.domain_id == HARDWARE_DOMAIN_ID, ready=self._session.preview_ready,
                )

            def result_callback(message: RemoteCommandResult) -> None:
                if message.source_id != self._source_id:
                    return
                successful = message.status in (
                    RemoteCommandResult.STATUS_RUNNING,
                    RemoteCommandResult.STATUS_SUCCEEDED,
                )
                self._command_results.ingest(message, successful)

            def rosout_callback(message: RosLog) -> None:
                self._session.ingest_remote_rosout(message)

            status_qos = rclpy.qos.QoSProfile(
                depth=1,
                reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            )
            rosout_qos = rclpy.qos.QoSProfile(
                depth=1000,
                reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
                durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL,
            )
            status_topic = f"{INTERFACE_PREFIX}/status"
            subscriptions = (
                node.create_subscription(
                    ControlStatus,
                    status_topic,
                    status_callback,
                    status_qos,
                ),
                node.create_subscription(
                    RemoteCommandResult,
                    f"{INTERFACE_PREFIX}/command_result",
                    result_callback,
                    50,
                ),
                node.create_subscription(
                    VideoStatus,
                    "/video_service/status",
                    self._video.update,
                    rclpy.qos.QoSProfile(
                        depth=1,
                        reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
                        durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL,
                    ),
                ),
                node.create_subscription(
                    VideoCaptureResult,
                    "/video_service/capture_result",
                    self._video.add_capture,
                    rclpy.qos.QoSProfile(
                        depth=256,
                        reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
                    ),
                ),
            )
            rosout_subscription = None
            if self._session.domain_id == HARDWARE_DOMAIN_ID:
                self._subscribe_calibration_config(node, status_qos)

            transport = self._command_transport(CommandEndpoints(
                node=node,
                flight=ServiceEndpoint(clients["flight"], FlightCommand.Request),
                waypoints=ServiceEndpoint(clients["waypoints"], ExecuteWaypoints.Request),
                origin=ServiceEndpoint(clients["origin"], SetGpsOrigin.Request),
                navigation=ServiceEndpoint(clients["navigation_mode"], SetNavigationMode.Request),
                backend=(ServiceEndpoint(backend_entities["client"], backend_entities["SetBool"].Request)
                         if backend_entities else None),
                motion_publisher=motion_publisher, motion_type=MotionIntent, waypoint_type=Waypoint,
            ))
            lease_entities = {
                "node": node,
                "clients": {"lease": clients["lease"]},
                "heartbeat_publisher": heartbeat_publisher,
                "AcquireControl": AcquireControl,
                "ControlHeartbeat": ControlHeartbeat,
            }
            lease_state = new_lease_state()
            self._session.mark_ready()
            monitor = StatusMonitor(self._state, self._events)

            while self._session.running and context.ok():
                # 仅实机会话/通讯检测创建 rosout 订阅；TRANSIENT_LOCAL 会补发远端
                # 节点启动日志，仿真会话则完全不订阅以避免本地 tee 日志重复。
                if self._session.remote_logs_enabled and rosout_subscription is None:
                    rosout_subscription = node.create_subscription(
                        RosLog,
                        "/rosout",
                        rosout_callback,
                        rosout_qos,
                    )
                elif (
                    not self._session.remote_logs_enabled
                    and rosout_subscription is not None
                ):
                    node.destroy_subscription(rosout_subscription)
                    rosout_subscription = None
                executor.spin_once(timeout_sec=0.02)
                backend_client = clients.get("avoidance_backend")
                self._backend.observe_service(backend_client.service_is_ready if backend_client is not None else None)
                monitor.observe_publishers(node.count_publishers(status_topic))
                transport.poll_services()
                self._update_lease(lease_entities, lease_state)
                transport.send_one()
                preview_publishers = self._preview.send_one(node, self._state.snapshot, preview_publishers)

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
            if executor is not None:
                try:
                    executor.shutdown(timeout_sec=1.0)
                except Exception:
                    pass
            if node is not None:
                try:
                    node.destroy_node()
                except Exception:
                    pass
            if context is not None:
                try:
                    if context.ok():
                        context.shutdown()
                except Exception:
                    pass

    def _subscribe_calibration_config(self, node, qos) -> None:
        """只读实时配置，点击起飞时不等待服务，也不读写飞机文件。"""
        topic = "/correction_service/status"
        try:
            from correction_interfaces.msg import CorrectionStatus
            from correction_service import INTERFACE_VERSION as correction_version

            required = {"interface_version", "service_available", "service_instance_id",
                        "config_fingerprint", "window_size", "configured_tag_ids", "tag_search_protocol"}
            if not required.issubset(CorrectionStatus.get_fields_and_field_types()):
                raise ValueError("本地校准状态接口缺少必要字段")

            def observe(status: CorrectionStatus) -> None:
                config = None
                error = warning = ""
                if status.interface_version != correction_version:
                    error = "校准服务接口版本不兼容"
                elif not status.service_available:
                    error = "校准服务报告不可用"
                elif not status.service_instance_id or not status.config_fingerprint or status.window_size <= 0:
                    warning = "校准服务配置不完整"
                elif node.count_publishers(topic) != 1:
                    error = "校准状态发布者不唯一或已离线"
                else:
                    config = CalibrationConfig(
                        frozenset(status.configured_tag_ids), status.window_size,
                        status.tag_search_protocol,
                    )
                    if getattr(status, "application_state_text", "") == "unknown":
                        warning = "校准应用结果未知"
                self._state.update_calibration(config, error, warning)

            node.create_subscription(CorrectionStatus, topic, observe, qos)
        except Exception as exc:
            self._state.update_calibration(None, f"校准状态订阅不可用：{exc}")
            self._events.warn("waypoints", f"起飞提示无法核对机载 Tag 配置：{exc}")

    def _create_avoidance_backend_entities(self, node: object, rclpy: object) -> dict:
        """创建标准消息可选接入点；任何缺失都不阻止原 ROS 客户端启动。"""
        try:
            from std_msgs.msg import String
            from std_srvs.srv import SetBool

            subscription = node.create_subscription(
                String, _BACKEND_STATUS_TOPIC, self._backend.update,
                rclpy.qos.QoSProfile(
                    depth=1,
                    reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
                    durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL,
                ),
            )
            client = node.create_client(SetBool, _BACKEND_SELECT_SERVICE)
            return {"client": client, "SetBool": SetBool, "backend_subscription": subscription}
        except Exception as exc:
            self._events.warn("avoidance", f"可选 FPGA 接口不可用，CPU 功能保持：{exc}")
            return {}

    def _update_lease(self, ros_entities: dict[str, object], state: dict) -> None:
        """按本轮服务回执与最新机载状态推进租约。"""
        self._lease.update(ros_entities, state, self.snapshot)

    def _next_lease_sequence(self, context_sequence: int = 0) -> int:
        """分配跨 context 单调租约序号。"""
        return self._lease.next_sequence(context_sequence)
