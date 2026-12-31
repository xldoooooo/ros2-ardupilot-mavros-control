"""单个 ROS 连接的节点、订阅和服务端点。只在工作线程内创建与销毁，不保存业务队列。"""

from __future__ import annotations

from collections.abc import Callable

from .command_results import RESULT_WINDOW, CommandResults
from .command_transport import CommandEndpoints, ServiceEndpoint
from .config import INTERFACE_PREFIX, LINE_FOLLOW_PROTOCOL, TAG_SEARCH_PROTOCOL
from .control_lease import LeaseEndpoints
from .event_log import EventLog
from .models import (
    MotionGuardMode,
    MotionGuardState,
    VehicleSnapshot,
    WaypointFlightStrategy,
    WaypointReferenceGenerator,
    WaypointTrackingController,
)
from .service_telemetry import BackendTelemetry, VideoTelemetry
from .vehicle_telemetry import VehicleTelemetry

# 订阅与发布者冲突统计使用同一个机载状态话题。
STATUS_TOPIC = f"{INTERFACE_PREFIX}/status"
_BACKEND_STATUS_TOPIC = "/avoidance/backend/status"
_BACKEND_SELECT_SERVICE = "/avoidance/backend/select"


def _require_motion_guard(name, fields, generated) -> None:
    """起飞、航点和状态都改变了线协议，混用旧生成物不能按默认模式发送。"""
    if name == "ControlStatus":
        required = {"locked_motion_guard": "uint8", "motion_guard_state": "uint8", "motion_guard_detail": "string"}
    else:
        required = {"motion_guard": "uint8"}
    for field, kind in required.items():
        if fields.get(field) != kind:
            raise RuntimeError(f"请重建 guided_interfaces，{name}.{field} 运动保护字段缺失或类型不兼容")
    if generated is None:
        return  # 宿主在隔离栈外仅静态读取字段，实际加载时再核对常量。
    codes = {f"MOTION_GUARD_{mode.name}": mode for mode in MotionGuardMode}
    if name == "ControlStatus":
        codes.update({f"GUARD_{state.name}": state for state in MotionGuardState})
    for code, value in codes.items():
        if getattr(generated, code, None) != value:
            raise RuntimeError(f"请重建 guided_interfaces，{name}.{code} 运动保护常量不兼容")


def require_flight_interfaces(fields_by_type: dict[str, dict[str, str]] | None = None) -> None:
    """连接和隔离预检共用实际生成类型检查，不能仅凭包版本申请控制权。"""
    if fields_by_type is None:
        from guided_interfaces import msg, srv

    for name in (
        "AcquireControl_Request", "AcquireControl_Response", "ControlHeartbeat", "ControlStatus",
        "MotionIntent", "CommandResult", "FlightCommand_Request", "ExecuteWaypoints_Request",
        "SetNavigationMode_Request", "SetGpsOrigin_Request",
    ):
        if fields_by_type is None:
            service, _, part = name.partition("_")
            kind = getattr(getattr(srv, service), part) if part else getattr(msg, name)
            fields = kind.get_fields_and_field_types()
        else:
            kind = None
            fields = fields_by_type.get(name, {})
        required = ["lease_generation"]
        if name == "AcquireControl_Request":
            required.extend(("client_instance", "cancel_acquire_sequence"))
        elif name == "ControlStatus":
            required.extend(("lease_client_instance", "lease_grant_sequence", "active_command_lease_generation"))
            if fields.get("active_command_source_id") != "string":
                raise RuntimeError("请重建 guided_interfaces，ControlStatus 缺少任务来源字段")
        for field in required:
            if fields.get(field) != "uint64":
                raise RuntimeError(f"请重建 guided_interfaces，缺少 {name}.{field} 持权字段")
        if name in ("ControlStatus", "FlightCommand_Request", "ExecuteWaypoints_Request"):
            _require_motion_guard(name, fields, kind)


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


def _path_interfaces_compatible(status_type, flight_type, waypoints_type) -> bool:
    """路径跟随复用原有字段，须额外核对实际生成的枚举及起飞锁定回读。"""
    for message_type in (status_type, flight_type.Request, waypoints_type.Request):
        fields = getattr(message_type, "get_fields_and_field_types", dict)()
        prefixes = ("active_", "locked_") if message_type is status_type else ("",)
        if (
            getattr(message_type, "REFERENCE_PATH_FOLLOW", None) != WaypointReferenceGenerator.PATH_FOLLOW
            or getattr(message_type, "TRACKING_TRAJECTORY_PD_DOB", None) != WaypointTrackingController.TRAJECTORY_PD_DOB
            or getattr(message_type, "STRATEGY_STRAIGHT", None) != WaypointFlightStrategy.STRAIGHT
            or fields.get("flight_strategy") != "uint8"
            or any(fields.get(prefix + name) != "uint8" for prefix in prefixes
                   for name in ("reference_generator", "tracking_controller"))
        ):
            return False
    return True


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


class RosConnection:
    """拥有本轮 ROS 资源，允许在创建过程的任一步失败后按序清理。"""

    def __init__(self, events: EventLog):
        self._events = events
        self._context = self._node = self._executor = None
        self._rosout_subscription = None

    def open(
        self, domain_id: int, *, hardware: bool, source_id: str,
        telemetry: VehicleTelemetry, video: VideoTelemetry, backend: BackendTelemetry,
        results: CommandResults, after_status: Callable[[VehicleSnapshot, object], None],
    ) -> tuple[CommandEndpoints, LeaseEndpoints]:
        """按原先的创建顺序注册 ROS 实体。返回各通道需要的端点，不共享可变字典。"""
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

        require_flight_interfaces()

        self._context = context = rclpy.Context()
        rclpy.init(
            args=["--ros-args", "--log-level", "warn"],
            context=context,
            domain_id=domain_id,
            signal_handler_options=rclpy.SignalHandlerOptions.NO,
        )
        self._node = node = rclpy.create_node(
            "ground_station_client", context=context
        )
        self._executor = executor = SingleThreadedExecutor(context=context)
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
        # 旧 overlay 仍能使用经典按键。绝不把连续杆量降级成速度增量。
        from guided_interfaces import msg
        stick_type = getattr(msg, "StickIntent", None)
        stick_publisher = (
            node.create_publisher(stick_type, f"{INTERFACE_PREFIX}/stick_intent", 5)
            if stick_type is not None else None
        )
        navigation = node.create_client(SetNavigationMode, f"{INTERFACE_PREFIX}/set_navigation_mode")
        lease = node.create_client(AcquireControl, f"{INTERFACE_PREFIX}/acquire_control")
        flight = node.create_client(FlightCommand, f"{INTERFACE_PREFIX}/flight_command")
        waypoints = node.create_client(ExecuteWaypoints, f"{INTERFACE_PREFIX}/execute_waypoints")
        origin = node.create_client(SetGpsOrigin, f"{INTERFACE_PREFIX}/set_gps_origin")
        backend_endpoint = self._backend_endpoint(node, rclpy, backend)

        line_interfaces_valid = _line_interfaces_compatible(ControlStatus, FlightCommand, ExecuteWaypoints)
        path_interfaces_valid = _path_interfaces_compatible(ControlStatus, FlightCommand, ExecuteWaypoints)
        tag_search_valid = _tag_search_interfaces_compatible(ControlStatus, ExecuteWaypoints)

        def status_callback(message: ControlStatus) -> None:
            telemetry.update(
                message, stick_available=stick_publisher is not None and stick_publisher.get_subscription_count() == 1,
                line_interfaces_valid=line_interfaces_valid, tag_search_valid=tag_search_valid,
                path_interfaces_valid=path_interfaces_valid,
            )
            after_status(telemetry.snapshot(), message)

        def result_callback(message: RemoteCommandResult) -> None:
            if message.source_id != source_id:
                return
            successful = message.status in (
                RemoteCommandResult.STATUS_RUNNING,
                RemoteCommandResult.STATUS_SUCCEEDED,
            )
            results.ingest(message, successful)

        status_qos = rclpy.qos.QoSProfile(
            depth=1,
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
        )
        self._rosout_type = RosLog
        self._rosout_qos = rclpy.qos.QoSProfile(
            depth=1000,
            reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
            durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._subscriptions = (
            node.create_subscription(
                ControlStatus,
                STATUS_TOPIC,
                status_callback,
                status_qos,
            ),
            node.create_subscription(
                RemoteCommandResult,
                f"{INTERFACE_PREFIX}/command_result",
                result_callback,
                RESULT_WINDOW,
            ),
            node.create_subscription(
                VideoStatus,
                "/video_service/status",
                video.update,
                rclpy.qos.QoSProfile(
                    depth=1,
                    reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
                    durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL,
                ),
            ),
        )
        if VideoCaptureResult.get_fields_and_field_types().get("lease_generation") == "uint64":
            self._subscriptions += (node.create_subscription(
                VideoCaptureResult, "/video_service/capture_result", video.add_capture,
                rclpy.qos.QoSProfile(depth=256, reliability=rclpy.qos.ReliabilityPolicy.RELIABLE),
            ),)
        else:
            self._events.warn("video", "已停用抓拍回执，需重建 guided_interfaces 以识别任务持权代次")
        if hardware:
            self._subscribe_calibration_config(node, status_qos, telemetry)

        commands = CommandEndpoints(
            node=node, flight=ServiceEndpoint(flight, FlightCommand.Request),
            waypoints=ServiceEndpoint(waypoints, ExecuteWaypoints.Request),
            origin=ServiceEndpoint(origin, SetGpsOrigin.Request),
            navigation=ServiceEndpoint(navigation, SetNavigationMode.Request), backend=backend_endpoint,
            motion_publisher=motion_publisher, motion_type=MotionIntent, waypoint_type=Waypoint,
            stick_publisher=stick_publisher, stick_type=stick_type,
        )
        return commands, LeaseEndpoints(node, lease, AcquireControl, ControlHeartbeat, heartbeat_publisher)

    def ok(self) -> bool:
        return self._context.ok()

    def status_publishers(self) -> int:
        """使用订阅状态的同一个节点和话题核对端点冲突。"""
        return self._node.count_publishers(STATUS_TOPIC)

    def spin_once(self, logs_enabled: Callable[[], bool], ingest_log: Callable) -> None:
        """仅实机或通讯检测订阅远端日志，仿真会话不重复接收本地日志。"""
        if logs_enabled() and self._rosout_subscription is None:
            self._rosout_subscription = self._node.create_subscription(
                self._rosout_type, "/rosout", ingest_log, self._rosout_qos,
            )
        elif not logs_enabled() and self._rosout_subscription is not None:
            self._node.destroy_subscription(self._rosout_subscription)
            self._rosout_subscription = None
        self._executor.spin_once(timeout_sec=0.02)

    def close(self) -> None:
        """独立尝试关闭 executor、节点和 context，清理异常不覆盖首个故障。"""
        executor, node, context = self._executor, self._node, self._context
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

    def _subscribe_calibration_config(self, node, qos, telemetry: VehicleTelemetry) -> None:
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
                telemetry.observe_calibration(status, correction_version, lambda: node.count_publishers(topic))

            node.create_subscription(CorrectionStatus, topic, observe, qos)
        except Exception as exc:
            telemetry.update_calibration(None, f"校准状态订阅不可用：{exc}")
            self._events.warn("waypoints", f"起飞提示无法核对机载 Tag 配置：{exc}")

    def _backend_endpoint(self, node, rclpy, backend: BackendTelemetry) -> ServiceEndpoint | None:
        """创建标准消息可选接入点；任何缺失都不阻止原 ROS 客户端启动。"""
        try:
            from std_msgs.msg import String
            from std_srvs.srv import SetBool

            self._backend_subscription = node.create_subscription(
                String, _BACKEND_STATUS_TOPIC, backend.update,
                rclpy.qos.QoSProfile(
                    depth=1,
                    reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
                    durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL,
                ),
            )
            client = node.create_client(SetBool, _BACKEND_SELECT_SERVICE)
            return ServiceEndpoint(client, SetBool.Request)
        except Exception as exc:
            self._events.warn("avoidance", f"可选 FPGA 接口不可用，CPU 功能保持：{exc}")
            return None
