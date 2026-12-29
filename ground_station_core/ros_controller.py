"""地面站 ROS 2 薄客户端：租约、命令协议、机载状态与结果桥接。"""

from __future__ import annotations

import json
import math
import os
import queue
import socket
import threading
import time
import uuid
from collections import deque
from dataclasses import replace

from .config import (
    AVOIDANCE_BACKEND_SWITCH_TIMEOUT_SECONDS,
    COMMAND_TTL_MS,
    HARDWARE_DISCOVERY_RANGE,
    HARDWARE_DOMAIN_ID,
    HEARTBEAT_PERIOD_SECONDS,
    INTERFACE_PREFIX,
    INTERFACE_VERSION,
    LEASE_DURATION_MS,
    LINE_FOLLOW_PROTOCOL,
    MAX_WAYPOINT_COUNT,
    TAG_SEARCH_PROTOCOL,
    detect_ros_distro,
)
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
from .route_tag_upload import RouteTagUpload, validate_route_tags
from .waypoint_io import RouteTag, WaypointCollection, normalize_waypoint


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


def _check_line_protocol(snapshot: VehicleSnapshot, strategy: int) -> None:
    """提交和实际发送均需确认本次连接的巡线能力。"""
    if strategy == WaypointFlightStrategy.LINE_FOLLOW:
        reason = snapshot.strategy_error(WaypointFlightStrategy.LINE_FOLLOW)
        if reason:
            raise ValueError(reason)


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


# 机载模式编号到地面快照枚举的固定协议映射。
_REMOTE_MODE_MAP = {
    0: FlightMode.IDLE,
    1: FlightMode.TAKEOFF,
    2: FlightMode.KEYBOARD,
    3: FlightMode.HOVER,
    4: FlightMode.WAYPOINT,
    5: FlightMode.LAND,
    6: FlightMode.FAILSAFE,
}

# 连续多个图查询周期均发现重复状态发布者才锁定冲突，过滤 DDS 发现瞬态。
_ENDPOINT_CONFLICT_OBSERVATIONS = 10

# 可选后端管理器周期上报；缺失不参与原 CPU 飞行门控。
_BACKEND_STATUS_STALE_SECONDS = 5.0
_BACKEND_STATUS_TOPIC = "/avoidance/backend/status"
_BACKEND_SELECT_SERVICE = "/avoidance/backend/select"

# These optional ROS discovery settings may explicitly point at the aircraft.
# Simulation temporarily removes them and restores the exact launch-time values
# when the same GUI switches back to the hardware transport.
_EXPLICIT_DISCOVERY_ENVIRONMENT = (
    "ROS_STATIC_PEERS",
    "ROS_DISCOVERY_SERVER",
)

# RViz 只读预览话题固定在地面站命名空间，避免与机载规划/感知话题混淆。
WAYPOINT_MARKERS_TOPIC = "/ground_station/waypoint_markers"
WAYPOINT_PATH_TOPIC = "/ground_station/waypoint_path"
VEHICLE_POSE_TOPIC = "/ground_station/vehicle_pose"
PREVIEW_FRAME_ID = "map"
# Map navigation keeps FCU coordinates in a distinct display frame from Odin map.
MAP_PREVIEW_FRAME_ID = "fcu_local"

# 航点球、编号文字与文字抬升量使用米制，适配当前小型四旋翼模型。
_WAYPOINT_MARKER_DIAMETER_METERS = 0.32
_WAYPOINT_LABEL_HEIGHT_METERS = 0.24
_WAYPOINT_LABEL_OFFSET_METERS = 0.30


def task_waypoint_to_local(
    waypoint, snapshot: VehicleSnapshot
) -> tuple[float, float, float, float]:
    """Transform task positions and heading into the FCU frame used by RViz."""
    if snapshot.navigation_frame == "odom":
        return tuple(waypoint)
    if not snapshot.navigation_ready or snapshot.navigation_frame != "map":
        raise ValueError(snapshot.navigation_detail or "地图定位未就绪，不能预览航点")
    tx, ty, tz, qx, qy, qz, qw = snapshot.task_to_local
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-8 or not math.isfinite(norm):
        raise ValueError("地图到飞控坐标变换无效")
    qx, qy, qz, qw = (v / norm for v in (qx, qy, qz, qw))

    def rotate(x, y, z):
        """Apply a normalized quaternion to one vector."""
        ux = 2.0 * (qy * z - qz * y)
        uy = 2.0 * (qz * x - qx * z)
        uz = 2.0 * (qx * y - qy * x)
        return (
            x + qw * ux + qy * uz - qz * uy,
            y + qw * uy + qz * ux - qx * uz,
            z + qw * uz + qx * uy - qy * ux,
        )

    x, y, z, yaw = waypoint[:4]
    x, y, z = rotate(x, y, z)
    hx, hy, _ = rotate(math.cos(yaw), math.sin(yaw), 0.0)
    return x + tx, y + ty, z + tz, math.atan2(hy, hx)


class _VehicleStateStore:
    """将机载聚合状态转换为线程安全快照，并处理链路新鲜度。"""

    _STATUS_STALE_SECONDS = 2.5
    # 与机载 validate_calibration_task 的校准状态有效期一致。
    _CALIBRATION_STALE_SECONDS = 3.0

    def __init__(self, source_id: str) -> None:
        """创建权威快照及用于链路诊断的有界接收统计。"""
        self._source_id = source_id
        self._lock = threading.RLock()
        self._snapshot = VehicleSnapshot()
        self._calibration: CalibrationConfig | None = None
        self._calibration_time = 0.0
        self._calibration_error = ""
        self._calibration_warning = ""
        self._last_status_time = 0.0
        self._status_count = 0
        self._endpoint_conflict = False
        # 仅保留最近 1024 个本地单调时钟时间戳，足够覆盖数十秒 10 Hz 状态流。
        self._status_times: deque[float] = deque(maxlen=1024)
        # 预览只读最近几帧，避免两个独立的 10 Hz 定时器重复或跳过位姿。
        self._preview: deque[tuple[float, int, VehicleSnapshot]] = deque(maxlen=4)

    def update(self, message, *, line_interfaces_valid: bool = False, tag_search_valid: bool = False) -> None:
        """用一条 ControlStatus 原子替换完整快照。"""
        mode = _REMOTE_MODE_MAP.get(int(message.control_mode), FlightMode.IDLE)
        with self._lock:
            endpoint_conflict = self._endpoint_conflict
        task_position = getattr(message, "task_position", message.position)
        task_velocity = getattr(message, "task_velocity", message.velocity)
        snapshot = VehicleSnapshot(
            onboard_available=True,
            interface_version=message.interface_version,
            connected=message.fcu_connected,
            armed=message.armed,
            on_ground=bool(getattr(message, "on_ground", False)),
            reboot_in_progress=bool(getattr(message, "reboot_in_progress", False)),
            calibration_active=bool(getattr(message, "calibration_active", False)),
            calibration_job_id=str(getattr(message, "calibration_job_id", "")),
            calibration_detail=str(getattr(message, "calibration_detail", "")),
            tag_search_protocol=int(message.tag_search_protocol) if tag_search_valid else 0,
            tag_search_id=int(getattr(message, "tag_search_id", -1)),
            tag_search_seen=bool(getattr(message, "tag_search_seen", False)),
            tag_search_phase=str(getattr(message, "tag_search_phase", "")) or "idle",
            tag_search_offset_m=float(getattr(message, "tag_search_offset_m", 0.0)),
            tag_search_limit_m=float(getattr(message, "tag_search_limit_m", 0.0)),
            tag_search_detail=str(getattr(message, "tag_search_detail", "")),
            autopilot_mode=message.autopilot_mode,
            navigation_frame=str(getattr(message, "navigation_frame", "odom")),
            navigation_ready=bool(getattr(message, "navigation_ready", True)),
            navigation_detail=str(getattr(message, "navigation_detail", "")),
            navigation_map=str(getattr(message, "navigation_map", "")),
            task_position=tuple(float(getattr(task_position, axis)) for axis in ("x", "y", "z")),
            task_velocity=tuple(float(getattr(task_velocity, axis)) for axis in ("x", "y", "z")),
            task_yaw=float(getattr(message, "task_yaw", message.yaw)),
            task_to_local=self._task_transform(message),
            x=message.position.x,
            y=message.position.y,
            z=message.position.z,
            yaw=message.yaw,
            vx=message.velocity.x,
            vy=message.velocity.y,
            vz=message.velocity.z,
            roll=message.roll,
            pitch=message.pitch,
            battery_valid=message.battery_valid,
            battery_voltage=message.battery_voltage,
            battery_current=message.battery_current,
            battery_percentage=message.battery_percentage,
            local_position_valid=message.local_position_valid,
            active_mode=mode,
            controller_active=message.controller_active,
            target_x=message.target_position.x,
            target_y=message.target_position.y,
            target_z=message.target_position.z,
            target_yaw=message.target_yaw,
            target_vx=message.target_velocity.x,
            target_vy=message.target_velocity.y,
            target_vz=message.target_velocity.z,
            target_ax=message.target_acceleration.x,
            target_ay=message.target_acceleration.y,
            target_az=message.target_acceleration.z,
            target_yaw_rate=message.target_yaw_rate,
            active_reference_generator=WaypointReferenceGenerator.from_value(
                message.active_reference_generator
            ),
            active_tracking_controller=WaypointTrackingController.from_value(
                message.active_tracking_controller
            ),
            reference_phase=int(message.reference_phase),
            flight_strategy=WaypointFlightStrategy.from_value(
                getattr(message, "flight_strategy", 0)
            ),
            line_follow_protocol=int(getattr(message, "line_follow_protocol", 0)) if line_interfaces_valid else 0,
            line_follow_detail=str(getattr(message, "line_follow_detail", "")),
            waypoint_configuration_locked=bool(
                getattr(message, "waypoint_configuration_locked", False)
            ),
            locked_reference_generator=WaypointReferenceGenerator.from_value(
                getattr(message, "locked_reference_generator", 0)
            ),
            locked_tracking_controller=WaypointTrackingController.from_value(
                getattr(message, "locked_tracking_controller", 0)
            ),
            avoidance_ready=bool(getattr(message, "avoidance_ready", False)),
            avoidance_state=int(getattr(message, "avoidance_state", 0)),
            avoidance_wait_remaining_seconds=float(
                getattr(message, "avoidance_wait_remaining_seconds", 0.0)
            ),
            avoidance_detail=str(getattr(message, "avoidance_detail", "")),
            lease_owner=message.lease_owner,
            lease_active=message.lease_active,
            control_authority=(
                not endpoint_conflict
                and message.lease_active
                and message.lease_owner == self._source_id
            ),
            active_command_sequence=message.active_command_sequence,
            waypoint_index=message.waypoint_index,
            waypoint_count=message.waypoint_count,
            waypoint_arrival_failure_count=message.waypoint_arrival_failure_count,
            vehicle_abnormal=message.vehicle_abnormal,
            vehicle_abnormal_reason=message.vehicle_abnormal_reason,
            message_rates_configured=message.message_rates_configured,
            thrust_mode_verified=message.thrust_mode_verified,
            hover_throttle=message.hover_throttle,
            endpoint_conflict=endpoint_conflict,
            setpoint_conflict=message.setpoint_conflict,
            failsafe_reason=message.failsafe_reason,
            status_message=message.status_message,
            control_rate_hz=message.control_rate_hz,
            max_jitter_ms=message.max_jitter_ms,
            deadline_miss_count=message.deadline_miss_count,
        )
        stamp = getattr(getattr(message, "header", None), "stamp", None)
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec if stamp else 0
        received_at = time.monotonic()
        with self._lock:
            self._snapshot = snapshot
            self._last_status_time = received_at
            self._status_count += 1
            self._status_times.append(received_at)
            self._preview.append((received_at, stamp_ns, snapshot))

    def preview_samples(self, after: float) -> tuple[tuple[float, int, VehicleSnapshot], ...]:
        """仅读取上次绘制后到达的样本，不消费控制快照或计算链路统计。"""
        with self._lock:
            if not self._preview or self._preview[-1][0] <= after:
                return ()
            return tuple(sample for sample in self._preview if sample[0] > after)

    @staticmethod
    def _task_transform(message) -> tuple[float, ...]:
        """Copy the ROS transform without retaining mutable message objects."""
        transform = getattr(message, "task_to_local", None)
        if transform is None:
            return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
        translation = tuple(
            float(getattr(transform.translation, axis)) for axis in ("x", "y", "z")
        )
        rotation = tuple(
            float(getattr(transform.rotation, axis)) for axis in ("x", "y", "z", "w")
        )
        return translation + rotation

    def update_calibration(self, config: CalibrationConfig | None, error: str = "", warning: str = "") -> None:
        """允许无效或冲突的状态立即撤销上次配置。"""
        with self._lock:
            self._calibration = config
            self._calibration_error = error
            self._calibration_warning = warning
            self._calibration_time = time.monotonic()

    def mark_disconnected(self) -> None:
        """本地仿真清理后立即清除旧机载/飞控连接状态。"""
        with self._lock:
            self._endpoint_conflict = False
            self._snapshot = VehicleSnapshot()
            self._calibration = None
            self._calibration_time = 0.0
            self._calibration_error = self._calibration_warning = ""
            self._last_status_time = 0.0
            self._status_count = 0
            self._status_times.clear()
            self._preview.clear()

    def set_endpoint_conflict(self, conflict: bool) -> None:
        """记录同一状态接口存在多个发布者，并立即反映到权威快照。"""
        with self._lock:
            conflict = bool(conflict)
            snapshot = self._snapshot
            # update 在锁外组装快照，旧冲突位可能晚到。两处一致且无需撤权才跳过复制。
            if self._endpoint_conflict != conflict:
                self._preview.clear()
            elif snapshot.endpoint_conflict is conflict and (
                not conflict or not snapshot.control_authority
            ):
                return
            self._endpoint_conflict = conflict
            self._snapshot = replace(
                snapshot,
                endpoint_conflict=conflict,
                control_authority=snapshot.control_authority and not conflict,
            )

    def observation(self) -> tuple[int, tuple[float, ...]]:
        """返回累计状态数与近期接收时刻，供纯订阅链路检测计算频率/间隔。"""
        with self._lock:
            return self._status_count, tuple(self._status_times)

    def snapshot(self) -> VehicleSnapshot:
        """返回快照；状态话题超时后不继续显示虚假的连接或控制权。"""
        with self._lock:
            snapshot = self._snapshot
            last_status_time = self._last_status_time
            calibration = self._calibration
            calibration_time = self._calibration_time
            calibration_error = self._calibration_error
            calibration_warning = self._calibration_warning
            status_times = tuple(self._status_times)
        now = time.monotonic()
        status_age = max(0.0, now - last_status_time) if last_status_time else 0.0
        recent_times = tuple(
            received_at
            for received_at in status_times
            if received_at >= now - 5.0
        )
        status_rate = 0.0
        if len(recent_times) >= 2 and recent_times[-1] > recent_times[0]:
            status_rate = (len(recent_times) - 1) / (
                recent_times[-1] - recent_times[0]
            )
        snapshot = replace(
            snapshot,
            status_rate_hz=status_rate,
            status_age_seconds=status_age,
            calibration_service_error=calibration_error or (
                "校准服务状态超时" if calibration_time and now - calibration_time > self._CALIBRATION_STALE_SECONDS else ""
            ),
            calibration_service_warning=calibration_warning,
            calibration_config=(
                calibration if now - calibration_time <= self._CALIBRATION_STALE_SECONDS else None
            ),
        )
        if snapshot.onboard_available and status_age > self._STATUS_STALE_SECONDS:
            return replace(
                snapshot,
                onboard_available=False,
                connected=False,
                armed=False,
                local_position_valid=False,
                active_mode=FlightMode.IDLE,
                controller_active=False,
                lease_active=False,
                control_authority=False,
                avoidance_ready=False,
                line_follow_protocol=0,
                line_follow_detail="",
                navigation_ready=False,
            )
        return snapshot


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
        self._running = False
        self._ready = False
        self._error: str | None = None
        self._lease_error = ""
        self._thread: threading.Thread | None = None
        self._lifecycle_lock = threading.RLock()
        self._active_domain_id: int | None = None
        self._active_discovery_range = ""
        self._hardware_discovery_environment = {
            name: os.environ.get(name)
            for name in _EXPLICIT_DISCOVERY_ENVIRONMENT
        }
        self._command_queue: queue.Queue[CommandRequest] = queue.Queue()
        # 预览是本地显示请求，不进入安全关键命令序号/租约通道；只保留最新快照。
        self._waypoint_preview_queue: queue.Queue[tuple] = queue.Queue(maxsize=1)
        self._waypoint_preview_enabled = threading.Event()
        self._last_preview_waypoints: tuple = ()
        self._last_preview_transform: tuple = ()
        self._last_preview_log_key: tuple | None = None
        self._ticket_lock = threading.Lock()
        self._next_ticket = 1
        # source_id 在一个 GUI 进程内稳定，因此租约序号也必须跨 ROS context
        # 单调递增；仿真/实机切换时回到 1 会被真机判为重复或乱序。
        self._lease_sequence_lock = threading.Lock()
        self._lease_sequence = 0

        self._result_condition = threading.Condition()
        self._result_sequence = 0
        self._results: deque[CommandResult] = deque(maxlen=512)
        self._ticket_results: dict[int, CommandResult] = {}
        self._video_lock = threading.RLock()
        self._video_snapshot = VideoServiceSnapshot()
        self._video_status_received_at = 0.0
        self._video_event_sequence = 0
        self._video_events: deque[VideoCaptureEvent] = deque(maxlen=512)
        self._backend_lock = threading.RLock()
        self._backend_snapshot = AvoidanceBackendSnapshot()
        self._backend_status_received_at = 0.0
        self._backend_service_available = False

        self._release_requested = threading.Event()
        self._release_finished = threading.Event()
        # ROS 客户端默认只观察；完整仿真/实机工作流明确开启后才允许申请租约。
        self._control_enabled = threading.Event()
        # 远端 rosout 仅在实机会话或通讯检测中进入 GUI，避免本地仿真日志重复。
        self._remote_logs_enabled = threading.Event()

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
        return self._ready

    @property
    def error(self) -> str | None:
        """返回客户端线程最后一次致命错误。"""
        return self._error

    @property
    def domain_id(self) -> int | None:
        """返回当前 ROS context 的 domain；未启动时返回 None。"""
        return self._active_domain_id

    @property
    def discovery_range(self) -> str:
        """返回当前 ROS context 的发现范围。"""
        return self._active_discovery_range

    @property
    def lease_error(self) -> str:
        """返回最近一次控制权申请失败原因。"""
        return self._lease_error

    @property
    def control_enabled(self) -> bool:
        """指示客户端是否获准申请/续租；新客户端默认仅观察。"""
        return self._control_enabled.is_set()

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
        """返回视频服务快照；transient 缓存超过三秒即标记为失联。"""
        with self._video_lock:
            snapshot = self._video_snapshot
            received_at = self._video_status_received_at
        age = max(0.0, time.monotonic() - received_at) if received_at else float("inf")
        if age > 3.0:
            return replace(
                snapshot,
                service_available=False,
                running=False,
                state="stale" if received_at else "unavailable",
                age_seconds=age,
            )
        return replace(snapshot, age_seconds=age)

    def avoidance_backend_snapshot(self) -> AvoidanceBackendSnapshot:
        """返回独立管理器实际状态；失联只标记未知，不虚构已切回 CPU。"""
        with self._backend_lock:
            snapshot = self._backend_snapshot
            received_at = self._backend_status_received_at
            service_available = self._backend_service_available
        age = max(0.0, time.monotonic() - received_at) if received_at else float("inf")
        if age > _BACKEND_STATUS_STALE_SECONDS:
            return replace(
                snapshot, manager_available=False, available=False, ready=False,
                source="unknown" if received_at or snapshot.backend == "fpga" else snapshot.source,
                error=("后端管理器状态超时，保留最后选择；实际后端和求解来源待确认"
                       if received_at else snapshot.error),
                age_seconds=age,
            )
        return replace(
            snapshot, manager_available=service_available,
            ready=snapshot.ready and service_available,
            available=snapshot.available and service_available,
            error=(snapshot.error or "后端切换服务不可用；保留最后选择")
                  if not service_available else snapshot.error,
            age_seconds=age,
        )

    def _ingest_avoidance_backend_status(self, message: object) -> None:
        """解析可选 JSON 状态；格式错误仅禁用 FPGA 选项。"""
        try:
            payload = json.loads(str(message.data))
            if (not isinstance(payload, dict) or payload.get("backend") not in {"cpu", "fpga"}
                    or not isinstance(payload.get("available"), bool)
                    or not isinstance(payload.get("ready"), bool)
                    or not isinstance(payload.get("error", ""), str)
                    or not isinstance(payload.get("source", ""), str)):
                raise ValueError("backend/available/ready/error/source 字段无效")
            if payload.get("source_confirmed", True) is False:
                # 管理器重启后的初值不是桥回读，不能把最后 FPGA 选择虚构为 CPU。
                with self._backend_lock:
                    previous = self._backend_snapshot
                payload = dict(payload, backend=previous.backend, ready=False, source="unknown",
                               error=payload.get("error") or "实际后端尚未确认，保留最后选择")
            snapshot = AvoidanceBackendSnapshot(
                backend=payload["backend"], available=payload["available"],
                ready=payload["ready"], error=payload.get("error", ""),
                source=payload.get("source", ""),
            )
            received_at = time.monotonic()
        except (AttributeError, TypeError, ValueError) as exc:
            with self._backend_lock:
                previous = self._backend_snapshot
            snapshot = replace(
                previous, manager_available=False, available=False, ready=False,
                source="unknown", error=f"后端状态无效，保留最后选择：{exc}",
            )
            received_at = 0.0
        with self._backend_lock:
            self._backend_snapshot = snapshot
            self._backend_status_received_at = received_at

    def _reset_avoidance_backend_runtime(self) -> None:
        """跨 ROS 环境时清除选择回读，不把 FPGA 偏好带入下一次连接。"""
        with self._backend_lock:
            self._backend_snapshot = AvoidanceBackendSnapshot()
            self._backend_status_received_at = 0.0
            self._backend_service_available = False

    def video_capture_results_after(self, sequence: int) -> list[VideoCaptureEvent]:
        """按地面站本地序号增量返回截图完成事件。"""
        with self._video_lock:
            return [item for item in self._video_events if item.event_sequence > sequence]

    def start(
        self,
        timeout: float = 5.0,
        *,
        domain_id: int | None = None,
        discovery_range: str | None = None,
    ) -> None:
        """按指定传输隔离启动客户端；domain 变化时安全重建 ROS context。"""
        desired_domain = int(
            os.environ.get("ROS_DOMAIN_ID", HARDWARE_DOMAIN_ID)
            if domain_id is None
            else domain_id
        )
        desired_discovery = str(
            os.environ.get(
                "ROS_AUTOMATIC_DISCOVERY_RANGE", HARDWARE_DISCOVERY_RANGE
            )
            if discovery_range is None
            else discovery_range
        ).strip().upper()
        if not 0 <= desired_domain <= 232:
            raise ValueError("ROS domain 必须在 [0, 232] 范围内")
        if desired_discovery not in {"LOCALHOST", "SUBNET"}:
            raise ValueError("ROS 发现范围只能是 LOCALHOST 或 SUBNET")

        with self._lifecycle_lock:
            same_transport = (
                self._running
                and self._active_domain_id == desired_domain
                and self._active_discovery_range == desired_discovery
            )
            old_thread_alive = self._thread is not None and self._thread.is_alive()
            if not same_transport and (self._running or old_thread_alive):
                self._events.info(
                    "ros",
                    f"正在从 domain {self._active_domain_id} 切换到 "
                    f"domain {desired_domain}",
                )
                self.stop()
                if self._thread is not None and self._thread.is_alive():
                    raise RuntimeError("旧 ROS context 未能在时限内停止，拒绝跨 domain 启动")

            if not same_transport:
                self._apply_transport_environment(
                    desired_domain, desired_discovery
                )
                self._state.mark_disconnected()
                self._reset_video_runtime()
                self._reset_avoidance_backend_runtime()
                self._discard_queued_commands("ROS 传输环境已切换，旧命令已取消")
                self._active_domain_id = desired_domain
                self._active_discovery_range = desired_discovery
                self._events.info(
                    "ros",
                    f"正在启动 ROS 2 客户端：{self._source_id}；"
                    f"domain={desired_domain}，发现={desired_discovery}",
                )
                self._running = True
                self._ready = False
                self._error = None
                self._release_requested.clear()
                self._release_finished.clear()
                self._control_enabled.clear()
                self._remote_logs_enabled.clear()
                self._waypoint_preview_enabled.clear()
                self._discard_waypoint_preview_requests()
                self._thread = threading.Thread(
                    target=self._spin,
                    args=(desired_domain,),
                    name="ground-station-ros-client",
                    daemon=True,
                )
                self._thread.start()

        deadline = time.monotonic() + timeout
        while not self._ready and self._error is None and time.monotonic() < deadline:
            time.sleep(0.05)
        if self._ready:
            self._events.info(
                "ros",
                f"ROS 2 客户端已就绪（domain {desired_domain}），等待机载控制服务",
            )
        elif self._error is None:
            self._events.warn("ros", f"ROS 2 客户端在 {timeout:.1f}s 内未就绪")

    def stop(self) -> None:
        """先主动释放远端控制租约，再关闭本地 ROS 客户端。"""
        with self._lifecycle_lock:
            if not self._running and (
                self._thread is None or not self._thread.is_alive()
            ):
                return
            self._events.info("ros", "正在释放控制租约并停止 ROS 2 客户端")
            self.release_control(timeout=1.5)
            self._running = False
            if self._thread is not None:
                self._thread.join(timeout=5.0)
            self._ready = False
            self._remote_logs_enabled.clear()
            self._control_enabled.clear()
            self._waypoint_preview_enabled.clear()
            self._discard_waypoint_preview_requests()
            self._state.mark_disconnected()
            self._reset_video_runtime()
            self._reset_avoidance_backend_runtime()
            if self._thread is None or not self._thread.is_alive():
                self._active_domain_id = None
                self._active_discovery_range = ""
                self._events.info("ros", "ROS 2 客户端已停止")
            else:
                self._error = "ROS 2 客户端线程停止超时"
                self._events.error("ros", self._error)

    def _apply_transport_environment(
        self, domain_id: int, discovery_range: str
    ) -> None:
        """让当前 context 及随后启动的本地 ROS 子进程继承同一隔离策略。"""
        os.environ["ROS_DOMAIN_ID"] = str(domain_id)
        if detect_ros_distro() == "humble":
            os.environ.pop("ROS_AUTOMATIC_DISCOVERY_RANGE", None)
            os.environ["ROS_LOCALHOST_ONLY"] = (
                "1" if discovery_range == "LOCALHOST" else "0"
            )
        else:
            os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = discovery_range
            os.environ.pop("ROS_LOCALHOST_ONLY", None)
        if discovery_range == "LOCALHOST":
            # domain 隔离 + LOCALHOST 发现范围强制仿真 DDS 只走回环；同时
            # 清除可能直指真机的显式 peer/server，避免绕过自动发现范围。
            for name in _EXPLICIT_DISCOVERY_ENVIRONMENT:
                os.environ.pop(name, None)
        else:
            for name, value in self._hardware_discovery_environment.items():
                if value is None:
                    os.environ.pop(name, None)
                else:
                    os.environ[name] = value

    def _discard_queued_commands(self, reason: str) -> None:
        """跨 domain 时拒绝旧队列，防止仿真命令进入后续实机 context。"""
        while True:
            try:
                command = self._command_queue.get_nowait()
            except queue.Empty:
                return
            self._emit_result(
                command.ticket, command.name, False, reason, final=True
            )

    def enable_control(self) -> None:
        """允许客户端自动申请控制租约；完整仿真/实机工作流显式调用。"""
        self._release_finished.clear()
        self._release_requested.clear()
        self._control_enabled.set()
        self._events.debug("lease", "已允许自动申请机载控制租约")

    def enable_remote_logs(self) -> None:
        """在实机会话或通讯检测中接收远端 ROS 日志，不改变远端状态。"""
        self._remote_logs_enabled.set()
        self._events.debug("ros", "已启用实机 ROS 日志只读接收")

    def disable_remote_logs(self) -> None:
        """停止把后续远端 ROS 日志写入 GUI 事件总线。"""
        self._remote_logs_enabled.clear()

    def release_control(self, timeout: float = 1.5) -> bool:
        """主动释放租约但保持状态订阅运行，实机进程不受影响。"""
        if not self._running:
            self._control_enabled.clear()
            return True
        was_enabled = self._control_enabled.is_set()
        self._control_enabled.clear()
        if not was_enabled and not self.snapshot().control_authority:
            # 仅观察会话从未持有租约，断开时不得发送多余 release 请求。
            self._release_finished.set()
            self._events.debug("lease", "仅观察会话没有控制租约，无需发送释放请求")
            return True
        self._events.info("lease", "正在主动释放机载控制租约")
        self._release_finished.clear()
        self._release_requested.set()
        released = self._release_finished.wait(timeout=timeout)
        if not released:
            self._events.warn("lease", "等待控制租约释放确认超时")
        return released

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
        _check_line_protocol(self.snapshot(), strategy_value)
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
        _check_line_protocol(snapshot, strategy_value)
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
            if self._active_domain_id != HARDWARE_DOMAIN_ID:
                raise ValueError("航线 Tag 只能写入当前实机会话")
            tags = dict(route_tags)
            validate_route_tags(points, tags)
            try:
                from correction_service.config import TagPose, format_tag_csv
            except ImportError as exc:
                raise ValueError(f"无法加载机载标记表格式：{exc}") from exc
            csv_text = format_tag_csv({
                key: TagPose(key, tag.x, tag.y, tag.z, math.radians(tag.yaw_deg), tag.size_m)
                for key, tag in tags.items()
            })
            tag_payload = {"route_tags": tags, "tag_csv": csv_text, "tag_snapshot": snapshot}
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
        """把最新航点快照交给 ROS 线程；不申请租约也不发送飞行命令。"""
        try:
            normalized = tuple(
                tuple(float(value) for value in waypoint[:4])
                for waypoint in waypoints
            )
        except (TypeError, ValueError) as exc:
            self._events.error("visualization", f"航点预览数据无效：{exc}")
            return False
        if any(
            len(waypoint) != 4
            or not all(math.isfinite(value) for value in waypoint)
            for waypoint in normalized
        ):
            self._events.error(
                "visualization", "航点预览要求每行包含四个有限数值 X/Y/Z/Yaw"
            )
            return False
        if not self._ready or self._active_domain_id is None:
            self._events.warn("visualization", "ROS 2 客户端未就绪，无法发布航点预览")
            return False

        self._last_preview_waypoints = normalized
        # 队列满时丢弃旧快照，确保快速编辑后只渲染最后一次完整列表。
        while True:
            try:
                self._waypoint_preview_queue.put_nowait(normalized)
                break
            except queue.Full:
                try:
                    self._waypoint_preview_queue.get_nowait()
                except queue.Empty:
                    continue
        self._waypoint_preview_enabled.set()
        return True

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

    def _discard_waypoint_preview_requests(self) -> None:
        """在 context 切换/停止时丢弃旧域中的本地预览快照。"""
        self._last_preview_transform = ()
        self._last_preview_log_key = None
        while True:
            try:
                self._waypoint_preview_queue.get_nowait()
            except queue.Empty:
                return

    def results_after(self, sequence: int) -> list[CommandResult]:
        """返回指定本地结果序号之后的增量事件。"""
        with self._result_condition:
            return [result for result in self._results if result.sequence > sequence]

    def wait_for_result(
        self, ticket: int, timeout: float, require_final: bool = True
    ) -> CommandResult | None:
        """供初始化流程与 CLI 等待机载命令的终态或进度。"""
        deadline = time.monotonic() + timeout
        with self._result_condition:
            while True:
                result = self._ticket_results.get(ticket)
                if result is not None and (result.final or not require_final):
                    return result
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return None
                self._result_condition.wait(timeout=remaining)

    def _reset_video_runtime(self) -> None:
        """切换 ROS 域时丢弃旧域视频状态，保留本地事件序号单调性。"""
        with self._video_lock:
            self._video_snapshot = VideoServiceSnapshot()
            self._video_status_received_at = 0.0
            self._video_events.clear()

    def _ingest_video_status(self, message: object) -> None:
        """把独立 VideoStatus 原子转换为不污染飞控快照的本地状态。"""
        snapshot = VideoServiceSnapshot(
            service_available=bool(getattr(message, "service_available", False)),
            interface_version=str(getattr(message, "interface_version", "")),
            running=bool(getattr(message, "running", False)),
            state=str(getattr(message, "state", "unavailable")),
            rtsp_url=str(getattr(message, "rtsp_url", "")),
            video_directory=str(getattr(message, "video_directory", "")),
            image_directory=str(getattr(message, "image_directory", "")),
            current_video_path=str(getattr(message, "current_video_path", "")),
            last_video_path=str(getattr(message, "last_video_path", "")),
            last_image_path=str(getattr(message, "last_image_path", "")),
            last_error=str(getattr(message, "last_error", "")),
            age_seconds=0.0,
        )
        with self._video_lock:
            self._video_snapshot = snapshot
            self._video_status_received_at = time.monotonic()

    def _ingest_video_capture_result(self, message: object) -> None:
        """为 ROS 截图结果分配地面站本地序号，供上位机投影增量消费。"""
        with self._video_lock:
            self._video_event_sequence += 1
            self._video_events.append(
                VideoCaptureEvent(
                    event_sequence=self._video_event_sequence,
                    source_id=str(getattr(message, "source_id", "")),
                    command_sequence=int(getattr(message, "sequence", 0)),
                    success=bool(getattr(message, "success", False)),
                    kind=int(getattr(message, "kind", 0)),
                    mission_sequence=int(getattr(message, "mission_sequence", 0)),
                    waypoint_index=int(getattr(message, "waypoint_index", 0)),
                    photo_no=str(getattr(message, "photo_no", "")),
                    path=str(getattr(message, "path", "")),
                    message=str(getattr(message, "message", "")),
                )
            )

    def _emit_result(
        self,
        ticket: int,
        command: str,
        success: bool,
        message: str,
        final: bool = True,
        waypoint_index: int = 0,
        waypoint_count: int = 0,
    ) -> None:
        """统一保存本地传输错误与远端可靠命令结果。"""
        with self._result_condition:
            self._result_sequence += 1
            result = CommandResult(
                self._result_sequence,
                ticket,
                command,
                success,
                message,
                final,
                waypoint_index,
                waypoint_count,
            )
            self._results.append(result)
            self._ticket_results[ticket] = result
            self._result_condition.notify_all()
        detail = f"{command} (ticket={ticket})：{message}"
        if not success:
            self._events.error("command", detail)
        elif final or command != "motion":
            self._events.info("command", detail)
        else:
            self._events.debug("command", detail)

    def _ingest_command_result(self, message: object, successful: bool) -> None:
        """保留机载可靠结果中用于 GUI 终态投影的航点计数。"""
        self._emit_result(
            int(getattr(message, "sequence", 0)),
            str(getattr(message, "command", "")),
            successful,
            str(getattr(message, "message", "")),
            bool(getattr(message, "final", True)),
            int(getattr(message, "waypoint_index", 0)),
            int(getattr(message, "waypoint_count", 0)),
        )

    def _spin(self, domain_id: int) -> None:
        """在独立 ROS context 中处理租约、服务 future 和状态订阅。"""
        context = None
        node = None
        executor = None
        ros_entities = {}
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
            visualization_entities: dict[str, object] = {"node": node}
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
                snapshot = self.snapshot()
                transform_key = (snapshot.navigation_frame, snapshot.navigation_ready, snapshot.task_to_local)
                if (self._waypoint_preview_enabled.is_set() and self._last_preview_waypoints
                        and transform_key != self._last_preview_transform):
                    self._last_preview_transform = transform_key
                    self.publish_waypoint_preview(self._last_preview_waypoints)
                # 仿真直接复用同域 MAVROS 位姿；只有实机预览需要地面聚合位姿。
                if (
                    self._active_domain_id == HARDWARE_DOMAIN_ID
                    and self._waypoint_preview_enabled.is_set()
                ):
                    try:
                        self._publish_vehicle_preview_pose(
                            visualization_entities, message
                        )
                    except Exception as exc:
                        self._waypoint_preview_enabled.clear()
                        self._events.error(
                            "visualization", f"实时位姿预览发布失败：{exc}"
                        )

            def result_callback(message: RemoteCommandResult) -> None:
                if message.source_id != self._source_id:
                    return
                successful = message.status in (
                    RemoteCommandResult.STATUS_RUNNING,
                    RemoteCommandResult.STATUS_SUCCEEDED,
                )
                self._ingest_command_result(message, successful)

            def video_status_callback(message: VideoStatus) -> None:
                self._ingest_video_status(message)

            def video_capture_callback(message: VideoCaptureResult) -> None:
                self._ingest_video_capture_result(message)

            def rosout_callback(message: RosLog) -> None:
                self._ingest_remote_rosout(message)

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
                    video_status_callback,
                    rclpy.qos.QoSProfile(
                        depth=1,
                        reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
                        durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL,
                    ),
                ),
                node.create_subscription(
                    VideoCaptureResult,
                    "/video_service/capture_result",
                    video_capture_callback,
                    rclpy.qos.QoSProfile(
                        depth=256,
                        reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
                    ),
                ),
            )
            rosout_subscription = None
            if self._active_domain_id == HARDWARE_DOMAIN_ID:
                self._subscribe_calibration_config(node, status_qos)

            ros_entities = {
                "node": node,
                "clients": clients,
                "motion_publisher": motion_publisher,
                "heartbeat_publisher": heartbeat_publisher,
                "AcquireControl": AcquireControl,
                "ControlHeartbeat": ControlHeartbeat,
                "MotionIntent": MotionIntent,
                "Waypoint": Waypoint,
                "FlightCommand": FlightCommand,
                "ExecuteWaypoints": ExecuteWaypoints,
                "SetGpsOrigin": SetGpsOrigin,
                "SetNavigationMode": SetNavigationMode,
                "subscriptions": subscriptions,
                **backend_entities,
            }
            pending_services: dict[int, tuple] = {}
            lease_state = {
                "sequence": 0,
                "future": None,
                "last_attempt": 0.0,
                "last_heartbeat": 0.0,
                "granted_hint": False,
                "grant_hint_deadline": 0.0,
                "release_future": None,
            }
            self._ready = True
            last_logged_snapshot = VehicleSnapshot()
            endpoint_conflict_observations = 0

            while self._running and context.ok():
                # 仅实机会话/通讯检测创建 rosout 订阅；TRANSIENT_LOCAL 会补发远端
                # 节点启动日志，仿真会话则完全不订阅以避免本地 tee 日志重复。
                if self._remote_logs_enabled.is_set() and rosout_subscription is None:
                    rosout_subscription = node.create_subscription(
                        RosLog,
                        "/rosout",
                        rosout_callback,
                        rosout_qos,
                    )
                elif (
                    not self._remote_logs_enabled.is_set()
                    and rosout_subscription is not None
                ):
                    node.destroy_subscription(rosout_subscription)
                    rosout_subscription = None
                executor.spin_once(timeout_sec=0.02)
                backend_client = clients.get("avoidance_backend")
                with self._backend_lock:
                    self._backend_service_available = bool(
                        backend_client is not None and backend_client.service_is_ready()
                    )
                if node.count_publishers(status_topic) > 1:
                    endpoint_conflict_observations += 1
                else:
                    endpoint_conflict_observations = 0
                self._state.set_endpoint_conflict(
                    endpoint_conflict_observations
                    >= _ENDPOINT_CONFLICT_OBSERVATIONS
                )
                current_snapshot = self.snapshot()
                self._log_status_transitions(last_logged_snapshot, current_snapshot)
                last_logged_snapshot = current_snapshot
                self._poll_pending_services(pending_services)
                self._update_lease(ros_entities, lease_state)
                self._process_one_command(ros_entities, pending_services)
                self._process_one_waypoint_preview(visualization_entities)

            self._release_finished.set()
        except Exception as exc:
            import traceback

            self._error = str(exc)
            self._events.error("ros", f"ROS 2 客户端线程异常：{exc}")
            print(f"[GS] ROS2 客户端线程异常: {exc}", flush=True)
            traceback.print_exc()
        finally:
            self._running = False
            self._ready = False
            self._release_finished.set()
            if upload := ros_entities.pop("tag_upload", None):
                self._emit_result(upload.command.ticket, "waypoints", False, "连接结束，Tag 未核对，航点未发送")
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
                String, _BACKEND_STATUS_TOPIC, self._ingest_avoidance_backend_status,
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

    def _ensure_waypoint_visualization_entities(
        self, entities: dict[str, object]
    ) -> None:
        """在 ROS executor 线程首次创建 RViz 标准消息发布者。"""
        if entities.get("marker_publisher") is not None:
            return

        import rclpy
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Path
        from visualization_msgs.msg import Marker, MarkerArray

        node = entities["node"]
        retained_qos = rclpy.qos.QoSProfile(
            depth=1,
            reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
            durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL,
        )
        pose_qos = rclpy.qos.QoSProfile(
            depth=1,
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            durability=rclpy.qos.DurabilityPolicy.VOLATILE,
        )
        entities.update(
            {
                "Marker": Marker,
                "MarkerArray": MarkerArray,
                "Path": Path,
                "PoseStamped": PoseStamped,
                "marker_publisher": node.create_publisher(
                    MarkerArray, WAYPOINT_MARKERS_TOPIC, retained_qos
                ),
                "path_publisher": node.create_publisher(
                    Path, WAYPOINT_PATH_TOPIC, retained_qos
                ),
                "vehicle_pose_publisher": node.create_publisher(
                    PoseStamped, VEHICLE_POSE_TOPIC, pose_qos
                ),
            }
        )

    def _process_one_waypoint_preview(
        self, entities: dict[str, object]
    ) -> None:
        """发布最新航点球、编号和逐点直连 Path；空列表会清除旧预览。"""
        try:
            waypoints = self._waypoint_preview_queue.get_nowait()
        except queue.Empty:
            return

        try:
            self._ensure_waypoint_visualization_entities(entities)
            marker_type = entities["Marker"]
            marker_array = entities["MarkerArray"]()
            path = entities["Path"]()
            pose_type = entities["PoseStamped"]
            # 保留型航点是静态标注，用最新 TF；地面时钟/旧发布时间不能作为机载 TF 查询时刻。
            stamp = path.header.stamp
            snapshot = self.snapshot()
            self._last_preview_transform = (
                snapshot.navigation_frame, snapshot.navigation_ready, snapshot.task_to_local
            )
            frame_id = (
                MAP_PREVIEW_FRAME_ID
                if snapshot.navigation_frame == "map" and snapshot.navigation_ready
                else PREVIEW_FRAME_ID
            )

            # 未定位时只清屏；使用固定显示系，避免缺少地图 TF 时清空消息反而积压。
            # DELETEALL 与新 ADD 放在同一有序 MarkerArray，缩短列表时不会残留旧编号。
            clear_marker = marker_type()
            clear_marker.header.frame_id = frame_id
            clear_marker.header.stamp = stamp
            clear_marker.action = marker_type.DELETEALL
            marker_array.markers.append(clear_marker)

            path.header.frame_id = frame_id
            path.header.stamp = stamp
            self._last_preview_waypoints = waypoints
            # Map-mode local values use an alias, never Odin's real map frame.
            local_waypoints = (
                tuple(task_waypoint_to_local(point, snapshot) for point in waypoints)
                if snapshot.navigation_ready else ()
            )
            for index, (x, y, z, yaw) in enumerate(local_waypoints):
                sphere = marker_type()
                sphere.header.frame_id = frame_id
                sphere.header.stamp = stamp
                sphere.ns = "ground_station_waypoints"
                sphere.id = index
                sphere.type = marker_type.SPHERE
                sphere.action = marker_type.ADD
                sphere.pose.position.x = x
                sphere.pose.position.y = y
                sphere.pose.position.z = z
                sphere.pose.orientation.w = 1.0
                sphere.scale.x = _WAYPOINT_MARKER_DIAMETER_METERS
                sphere.scale.y = _WAYPOINT_MARKER_DIAMETER_METERS
                sphere.scale.z = _WAYPOINT_MARKER_DIAMETER_METERS
                sphere.color.r = 0.10
                sphere.color.g = 0.55
                sphere.color.b = 0.95
                sphere.color.a = 0.95
                marker_array.markers.append(sphere)

                label = marker_type()
                label.header.frame_id = frame_id
                label.header.stamp = stamp
                label.ns = "ground_station_waypoint_labels"
                label.id = index
                label.type = marker_type.TEXT_VIEW_FACING
                label.action = marker_type.ADD
                label.pose.position.x = x
                label.pose.position.y = y
                label.pose.position.z = z + _WAYPOINT_LABEL_OFFSET_METERS
                label.pose.orientation.w = 1.0
                label.scale.z = _WAYPOINT_LABEL_HEIGHT_METERS
                label.color.r = 0.08
                label.color.g = 0.12
                label.color.b = 0.18
                label.color.a = 1.0
                label.text = str(index + 1)
                marker_array.markers.append(label)

                pose = pose_type()
                pose.header.frame_id = frame_id
                pose.header.stamp = stamp
                pose.pose.position.x = x
                pose.pose.position.y = y
                pose.pose.position.z = z
                pose.pose.orientation.z = math.sin(yaw * 0.5)
                pose.pose.orientation.w = math.cos(yaw * 0.5)
                path.poses.append(pose)

            entities["marker_publisher"].publish(marker_array)
            entities["path_publisher"].publish(path)
            log_key = (waypoints, frame_id, snapshot.navigation_ready)
            if log_key != self._last_preview_log_key:
                self._last_preview_log_key = log_key
                self._events.info(
                    "visualization",
                    f"RViz 航点预览已发布：{len(local_waypoints)} 个航点、"
                    f"{max(0, len(local_waypoints) - 1)} 段直线；frame={frame_id}，"
                    f"定位{'就绪' if snapshot.navigation_ready else '未就绪'}",
                )
        except Exception as exc:
            self._waypoint_preview_enabled.clear()
            self._events.error("visualization", f"航点预览发布失败：{exc}")

    @staticmethod
    def _publish_vehicle_preview_pose(
        entities: dict[str, object], status_message: object
    ) -> None:
        """把机载权威 ControlStatus 欧拉角转换为本地 RViz PoseStamped。"""
        publisher = entities.get("vehicle_pose_publisher")
        pose_type = entities.get("PoseStamped")
        if publisher is None or pose_type is None:
            return
        if not bool(getattr(status_message, "local_position_valid", False)):
            return
        if (getattr(status_message, "navigation_frame", "odom") == "map"
                and not bool(getattr(status_message, "navigation_ready", False))):
            return

        position = getattr(status_message, "position")
        roll = float(getattr(status_message, "roll"))
        pitch = float(getattr(status_message, "pitch"))
        yaw = float(getattr(status_message, "yaw"))
        values = (
            float(position.x),
            float(position.y),
            float(position.z),
            roll,
            pitch,
            yaw,
        )
        if not all(math.isfinite(value) for value in values):
            return

        half_roll = roll * 0.5
        half_pitch = pitch * 0.5
        half_yaw = yaw * 0.5
        cr, sr = math.cos(half_roll), math.sin(half_roll)
        cp, sp = math.cos(half_pitch), math.sin(half_pitch)
        cy, sy = math.cos(half_yaw), math.sin(half_yaw)

        pose = pose_type()
        pose.header.frame_id = (
            MAP_PREVIEW_FRAME_ID
            if getattr(status_message, "navigation_frame", "odom") == "map"
            else PREVIEW_FRAME_ID
        )
        # 保留机载状态源时刻，避免地面接收时刻替换采样时刻。
        header = getattr(status_message, "header", None)
        pose.header.stamp = (
            header.stamp if header is not None else entities["node"].get_clock().now().to_msg()
        )
        (
            pose.pose.position.x,
            pose.pose.position.y,
            pose.pose.position.z,
        ) = values[:3]
        pose.pose.orientation.x = sr * cp * cy - cr * sp * sy
        pose.pose.orientation.y = cr * sp * cy + sr * cp * sy
        pose.pose.orientation.z = cr * cp * sy - sr * sp * cy
        pose.pose.orientation.w = cr * cp * cy + sr * sp * sy
        publisher.publish(pose)

    def _log_status_transitions(
        self, previous: VehicleSnapshot, current: VehicleSnapshot
    ) -> None:
        """在 ROS 源端将关键权威状态变化转换为已分级日志事件。"""
        if previous.onboard_available != current.onboard_available:
            if current.onboard_available:
                self._events.info(
                    "onboard",
                    f"机载控制服务已发现，接口版本 {current.interface_version or '--'}",
                )
            else:
                self._events.warn("onboard", "机载状态超时，连接已标记为不可用")
        if (
            current.interface_version
            and current.interface_version != INTERFACE_VERSION
            and current.interface_version != previous.interface_version
        ):
            self._events.error(
                "onboard",
                f"接口版本不兼容：地面站 {INTERFACE_VERSION} / "
                f"机载端 {current.interface_version}",
            )
        if previous.connected != current.connected:
            if current.connected:
                self._events.info("flight-controller", "飞控链路已连接")
            else:
                self._events.warn("flight-controller", "飞控链路已断开")
        if previous.control_authority != current.control_authority:
            if current.control_authority:
                self._events.info("lease", "已获得机载控制权")
            else:
                owner = current.lease_owner or "无"
                self._events.warn("lease", f"已失去机载控制权（当前持有者：{owner}）")
        if previous.endpoint_conflict != current.endpoint_conflict:
            if current.endpoint_conflict:
                self._events.error(
                    "ros",
                    "检测到多个 /onboard_control/status 发布者，已停止全部控制传输",
                )
            else:
                self._events.info("ros", "机载状态发布者冲突已解除")
        if current.onboard_available and (
            not previous.onboard_available
            or (previous.navigation_frame, previous.navigation_ready, previous.navigation_detail)
            != (current.navigation_frame, current.navigation_ready, current.navigation_detail)
        ):
            message = f"任务坐标系 {current.navigation_frame} · {current.navigation_detail or ('定位已就绪' if current.navigation_ready else '定位未就绪')}"
            if current.navigation_ready:
                self._events.info("navigation", message)
            else:
                self._events.warn("navigation", message)
        if previous.armed != current.armed:
            if current.armed:
                self._events.warn("flight-controller", "飞行器已武装")
            else:
                self._events.info("flight-controller", "飞行器已解除武装")
        if previous.active_mode is not current.active_mode:
            if current.active_mode is FlightMode.FAILSAFE:
                self._events.error("onboard", "机载控制进入失联保护模式")
            else:
                self._events.info("onboard", f"控制模式：{current.active_mode.value}")
        if not previous.setpoint_conflict and current.setpoint_conflict:
            self._events.error("onboard", "检测到姿态 setpoint 多发布者冲突")
        if (
            current.failsafe_reason
            and current.failsafe_reason != previous.failsafe_reason
        ):
            self._events.error("onboard", f"失联保护原因：{current.failsafe_reason}")
        if current.status_message and current.status_message != previous.status_message:
            self._events.debug("onboard", current.status_message)
        # 空闲、未武装时仍保留计数供工程面板观察，但不把普通桌面调度抖动
        # 逐次升级为 WARN；控制器工作或飞机已武装时继续完整告警。
        if (
            current.deadline_miss_count > previous.deadline_miss_count
            and (current.controller_active or current.armed)
        ):
            self._events.warn(
                "controller",
                f"控制周期超期累计 {current.deadline_miss_count} 次，"
                f"最大抖动 {current.max_jitter_ms:.3f} ms",
            )

    def _ingest_remote_rosout(self, message) -> None:
        """原样接收实机会话 rosout 文本，并映射 ROS 原生严重度。"""
        if not self._remote_logs_enabled.is_set():
            return
        logger_name = str(getattr(message, "name", "") or "unknown").strip("/")
        if logger_name == "ground_station_client":
            return
        ros_level = int(getattr(message, "level", 20))
        if ros_level >= 40:
            level = 40
        elif ros_level >= 30:
            level = 30
        elif ros_level >= 20:
            level = 20
        else:
            level = 10
        self._events.emit(
            level,
            f"remote-rosout:{logger_name}",
            str(getattr(message, "msg", "")),
        )

    def _update_lease(self, ros_entities: dict[str, object], state: dict) -> None:
        """仅在明确授权后申请/续租，并在关闭前主动释放。"""
        node = ros_entities["node"]
        client = ros_entities["clients"]["lease"]
        now = time.monotonic()

        release_future = state["release_future"]
        if release_future is not None and release_future.done():
            state["granted_hint"] = False
            state["grant_hint_deadline"] = 0.0
            self._release_finished.set()
            self._release_requested.clear()
            state["release_future"] = None

        snapshot = self.snapshot()
        compatible = (
            snapshot.onboard_available
            and snapshot.interface_version == INTERFACE_VERSION
            and not snapshot.endpoint_conflict
        )
        if (
            snapshot.interface_version
            and snapshot.interface_version != INTERFACE_VERSION
        ):
            self._lease_error = (
                f"接口版本不兼容：地面站 {INTERFACE_VERSION} / "
                f"机载端 {snapshot.interface_version}"
            )
            return

        lease_future = state["future"]
        if lease_future is not None and lease_future.done():
            try:
                response = lease_future.result()
                state["granted_hint"] = bool(response and response.granted)
                state["grant_hint_deadline"] = (
                    now + 1.0 if state["granted_hint"] else 0.0
                )
                self._lease_error = "" if state["granted_hint"] else response.message
            except Exception as exc:
                state["granted_hint"] = False
                state["grant_hint_deadline"] = 0.0
                self._lease_error = f"控制权申请异常: {exc}"
            state["future"] = None

        if snapshot.endpoint_conflict:
            self._lease_error = "检测到多个机载状态发布者，控制传输已禁用"
            self._control_enabled.clear()
            state["granted_hint"] = False
            state["grant_hint_deadline"] = 0.0
            self._release_requested.clear()
            self._release_finished.set()
            return

        # 服务响应先于状态消息到达时短暂相信 granted；若机载进程已重启且
        # 一秒后仍未报告本客户端持权，则重新申请租约，避免永久只发无效心跳。
        if (
            state["granted_hint"]
            and snapshot.onboard_available
            and not snapshot.control_authority
            and now >= state.get("grant_hint_deadline", 0.0)
        ):
            state["granted_hint"] = False
            state["grant_hint_deadline"] = 0.0

        if self._release_requested.is_set():
            # 等待正在途中的 acquire 完成，避免刚获租约便在本地误判为无需释放。
            if state["future"] is not None:
                return
            owns_control = snapshot.control_authority or state["granted_hint"]
            if (
                owns_control
                and state["release_future"] is None
                and client.service_is_ready()
            ):
                request = ros_entities["AcquireControl"].Request()
                state["sequence"] = self._next_lease_sequence(state["sequence"])
                request.stamp = node.get_clock().now().to_msg()
                request.source_id = self._source_id
                request.sequence = state["sequence"]
                request.lease_duration_ms = LEASE_DURATION_MS
                request.release = True
                state["release_future"] = client.call_async(request)
            elif state["release_future"] is None:
                state["granted_hint"] = False
                state["grant_hint_deadline"] = 0.0
                self._release_requested.clear()
                self._release_finished.set()
            return

        # 默认仅观察：即便发现兼容服务，也不申请租约或发布心跳。
        if not self._control_enabled.is_set():
            return

        owns_control = snapshot.control_authority or state["granted_hint"]
        if owns_control and now - state["last_heartbeat"] >= HEARTBEAT_PERIOD_SECONDS:
            heartbeat = ros_entities["ControlHeartbeat"]()
            state["sequence"] = self._next_lease_sequence(state["sequence"])
            heartbeat.header.stamp = node.get_clock().now().to_msg()
            heartbeat.source_id = self._source_id
            heartbeat.sequence = state["sequence"]
            heartbeat.lease_duration_ms = LEASE_DURATION_MS
            ros_entities["heartbeat_publisher"].publish(heartbeat)
            state["last_heartbeat"] = now

        if (
            compatible
            and not owns_control
            and state["future"] is None
            and client.service_is_ready()
            and now - state["last_attempt"] >= 1.0
        ):
            request = ros_entities["AcquireControl"].Request()
            state["sequence"] = self._next_lease_sequence(state["sequence"])
            request.stamp = node.get_clock().now().to_msg()
            request.source_id = self._source_id
            request.sequence = state["sequence"]
            request.lease_duration_ms = LEASE_DURATION_MS
            request.release = False
            state["future"] = client.call_async(request)
            state["last_attempt"] = now

    def _next_lease_sequence(self, context_sequence: int = 0) -> int:
        """分配跨 context 单调租约序号，并兼容现有上下文的局部计数。"""
        with self._lease_sequence_lock:
            self._lease_sequence = max(
                self._lease_sequence, int(context_sequence)
            ) + 1
            return self._lease_sequence

    def _process_one_command(
        self, ros_entities: dict[str, object], pending_services: dict[int, tuple]
    ) -> None:
        """每轮最多发送一个高层请求，保持客户端事件循环可响应。"""
        upload = ros_entities.get("tag_upload")
        tags_verified = False
        try:
            command = self._command_queue.get_nowait()
        except queue.Empty:
            if upload is None:
                return
            command = upload.command
        if upload is not None:
            # 仅在本线程轮询，不从异步回调续发。新命令（含降落、接管）立即抢占。
            try:
                if command is not upload.command:
                    raise ValueError("已被新命令接管")
                if not self._control_enabled.is_set() or self._active_domain_id != HARDWARE_DOMAIN_ID:
                    raise ValueError("实机控制会话已结束")
                if not ros_entities["clients"]["waypoints"].service_is_ready():
                    raise ValueError("机载航点服务不可用")
                snapshot = self.snapshot()
                if command.argument.get("tag_search") and (reason := snapshot.tag_search_error()):
                    raise ValueError(reason)
                if not upload.poll(snapshot):
                    return
            except Exception as exc:  # noqa: BLE001 - ROS future 与服务发现失败均不得续发航点。
                hint = "，请核对机载缓存" if upload.future is not None else ""
                self._emit_result(upload.command.ticket, "waypoints", False, f"Tag 下发中止，航点未发送：{exc}{hint}")
            else:
                tags_verified = True
                self._events.info("waypoints", f"已核对机载缓存的 {len(upload.tags)} 个 Tag，提交航点")
            ros_entities.pop("tag_upload")
            try:
                upload.close()
            except Exception as exc:  # noqa: BLE001 - 清理异常不得阻止接管命令。
                self._events.warn("waypoints", f"清理 Tag 客户端失败：{exc}")
            if command is upload.command and not tags_verified:
                return

        snapshot = self.snapshot()
        if not snapshot.onboard_available:
            self._emit_result(
                command.ticket, command.name, False, "机载控制服务不可用"
            )
            return
        if snapshot.endpoint_conflict:
            self._emit_result(
                command.ticket,
                command.name,
                False,
                "检测到多个机载状态发布者，拒绝发送任何命令",
            )
            return
        if snapshot.interface_version != INTERFACE_VERSION:
            self._emit_result(
                command.ticket,
                command.name,
                False,
                f"接口版本不兼容：期望 {INTERFACE_VERSION}，收到 "
                f"{snapshot.interface_version or '--'}",
            )
            return
        if not self._control_enabled.is_set():
            self._emit_result(
                command.ticket,
                command.name,
                False,
                "客户端尚未启用控制会话",
            )
            return
        if not snapshot.control_authority:
            owner = snapshot.lease_owner or "无"
            self._emit_result(
                command.ticket,
                command.name,
                False,
                f"地面站未持有控制权（当前持有者: {owner}）",
            )
            return

        node = ros_entities["node"]
        clients = ros_entities["clients"]
        try:
            if command.name in {"takeoff", "waypoints"} and isinstance(command.argument, dict):
                strategy = int(command.argument.get("strategy", 0))
                _check_line_protocol(snapshot, strategy)
                if strategy == WaypointFlightStrategy.LINE_FOLLOW and not all(
                    clients[key].service_is_ready() for key in ("flight", "waypoints")
                ):
                    raise RuntimeError("巡线需要机载飞行命令和航点服务均已就绪")
            if command.name == "motion":
                message = ros_entities["MotionIntent"]()
                message.header.stamp = node.get_clock().now().to_msg()
                message.source_id = self._source_id
                message.sequence = command.ticket
                message.ttl_ms = COMMAND_TTL_MS
                (
                    message.velocity_delta.x,
                    message.velocity_delta.y,
                    message.velocity_delta.z,
                    message.yaw_rate_delta,
                ) = (float(value) for value in command.argument)
                ros_entities["motion_publisher"].publish(message)
                self._emit_result(
                    command.ticket,
                    command.name,
                    True,
                    "运动意图已发送，等待机载确认",
                    final=False,
                )
                return

            if command.name == "avoidance_backend":
                if (snapshot.armed or not snapshot.on_ground or snapshot.reboot_in_progress
                        or snapshot.controller_active or snapshot.active_mode is not FlightMode.IDLE
                        or snapshot.waypoint_count != 0):
                    raise RuntimeError("只能在落地、未解锁且无任务时切换避障后端")
                backend = self.avoidance_backend_snapshot()
                if not backend.manager_available:
                    raise RuntimeError(backend.error or "可选后端管理器不可用")
                if command.argument == "fpga" and not backend.available:
                    raise RuntimeError(backend.error or "FPGA 模块未安装或配置不可用")
                client = clients.get("avoidance_backend")
                if client is None or not client.service_is_ready():
                    raise RuntimeError("可选后端切换服务不可用")
                request = ros_entities["SetBool"].Request()
                request.data = command.argument == "fpga"
                future = client.call_async(request)
            elif command.name == "navigation_mode":
                client = clients["navigation_mode"]
                if not client.service_is_ready():
                    raise RuntimeError("机载导航切换服务不可用")
                request = ros_entities["SetNavigationMode"].Request()
                request.stamp = node.get_clock().now().to_msg()
                request.source_id = self._source_id
                request.sequence = command.ticket
                request.ttl_ms = COMMAND_TTL_MS
                request.mode = str(command.argument)
                future = client.call_async(request)
            elif command.name == "waypoints":
                client = clients["waypoints"]
                if not client.service_is_ready():
                    raise RuntimeError("机载航点服务不可用")
                # 兼容旧内部调用默认到完整基线；生产 GUI 总是显式传三项选择。
                payload = command.argument
                search_enabled = isinstance(payload, dict) and payload.get("tag_search", False)
                if search_enabled and (reason := snapshot.tag_search_error()):
                    raise ValueError(reason)
                if isinstance(payload, dict):
                    if payload.get("route_tags") and not tags_verified:
                        ros_entities["tag_upload"] = RouteTagUpload(node, command, self._tag_source)
                        return
                    waypoint_values = payload.get("waypoints", ())
                    strategy_value = int(payload.get("strategy", 0))
                    generator_value = int(payload.get("reference_generator", 0))
                    tracking_value = int(payload.get("tracking_controller", 0))
                    photo_no_values = tuple(payload.get("photo_nos", ()))
                else:
                    waypoint_values = payload
                    strategy_value = 0
                    generator_value = 0
                    tracking_value = 0
                    photo_no_values = ()
                request = ros_entities["ExecuteWaypoints"].Request()
                if search_enabled:
                    request.tag_search_protocol = TAG_SEARCH_PROTOCOL
                request.stamp = node.get_clock().now().to_msg()
                request.source_id = self._source_id
                request.sequence = command.ticket
                request.ttl_ms = COMMAND_TTL_MS
                request.flight_strategy = strategy_value
                if strategy_value == WaypointFlightStrategy.LINE_FOLLOW:
                    request.line_follow_protocol = LINE_FOLLOW_PROTOCOL
                request.reference_generator = generator_value
                request.tracking_controller = tracking_value
                request.coordinate_frame = (
                    str(payload.get("coordinate_frame", "")) if isinstance(payload, dict) else ""
                )
                request.local_coordinates = (
                    bool(payload.get("local_coordinates", False)) if isinstance(payload, dict) else False
                )
                for position, values in enumerate(waypoint_values):
                    point = normalize_waypoint(values)
                    waypoint = ros_entities["Waypoint"]()
                    waypoint.position.x = point.x
                    waypoint.position.y = point.y
                    waypoint.position.z = point.z
                    waypoint.yaw = point.yaw
                    waypoint.has_photo_no = position < len(photo_no_values)
                    waypoint.photo_no = (
                        str(photo_no_values[position])
                        if waypoint.has_photo_no
                        else ""
                    )
                    # 旧四项记录也显式写普通点默认值，不继承消息构造器的行为。
                    waypoint.is_inspection = point.is_inspection
                    waypoint.is_calibration = point.is_calibration
                    waypoint.calibration_tag_id = point.calibration_tag_id
                    waypoint.continue_window = point.continue_window
                    request.waypoints.append(waypoint)
                if tags_verified and (not self._command_queue.empty() or not self._control_enabled.is_set()):
                    raise RuntimeError("Tag 已保存，收到接管或断开请求，航点未发送")
                future = client.call_async(request)
            elif command.name == "set_gp_origin":
                client = clients["origin"]
                if not client.service_is_ready():
                    raise RuntimeError("机载 GPS 原点服务不可用")
                request = ros_entities["SetGpsOrigin"].Request()
                request.stamp = node.get_clock().now().to_msg()
                request.source_id = self._source_id
                request.sequence = command.ticket
                request.ttl_ms = COMMAND_TTL_MS
                (
                    request.origin.latitude,
                    request.origin.longitude,
                    request.origin.altitude,
                ) = (float(value) for value in command.argument)
                future = client.call_async(request)
            else:
                client = clients["flight"]
                if not client.service_is_ready():
                    raise RuntimeError("机载飞行命令服务不可用")
                command_codes = {
                    "reboot_fcu": ros_entities["FlightCommand"].Request.COMMAND_REBOOT_FCU,
                    "takeoff": ros_entities["FlightCommand"].Request.COMMAND_TAKEOFF,
                    "land": ros_entities["FlightCommand"].Request.COMMAND_LAND,
                    "hover": ros_entities["FlightCommand"].Request.COMMAND_HOVER,
                    "cancel": ros_entities["FlightCommand"].Request.COMMAND_CANCEL,
                    "set_rates": (
                        ros_entities["FlightCommand"].Request.COMMAND_CONFIGURE_RATES
                    ),
                    "clear_abnormal": (
                        ros_entities["FlightCommand"].Request.COMMAND_CLEAR_ABNORMAL
                    ),
                }
                if command.name not in command_codes:
                    raise RuntimeError(f"未知命令: {command.name}")
                request = ros_entities["FlightCommand"].Request()
                request.stamp = node.get_clock().now().to_msg()
                request.source_id = self._source_id
                request.sequence = command.ticket
                request.ttl_ms = COMMAND_TTL_MS
                request.command = command_codes[command.name]
                if command.name == "takeoff" and isinstance(command.argument, dict):
                    request.value = float(command.argument["altitude"])
                    request.flight_strategy = int(command.argument["strategy"])
                    if request.flight_strategy == WaypointFlightStrategy.LINE_FOLLOW:
                        request.line_follow_protocol = LINE_FOLLOW_PROTOCOL
                    request.reference_generator = int(command.argument["reference_generator"])
                    request.tracking_controller = int(command.argument["tracking_controller"])
                else:
                    request.value = float(command.argument or 0.0)
                future = client.call_async(request)

            pending_services[command.ticket] = (
                future,
                command,
                time.monotonic() + (
                    AVOIDANCE_BACKEND_SWITCH_TIMEOUT_SECONDS
                    if command.name == "avoidance_backend" else 6.0
                ),
            )
        except Exception as exc:
            self._emit_result(
                command.ticket, command.name, False, f"发送 {command.name} 失败: {exc}"
            )

    def _poll_pending_services(self, pending_services: dict[int, tuple]) -> None:
        """将服务级拒绝/超时转换为 GUI 可见终态；执行结果由机载话题返回。"""
        now = time.monotonic()
        for ticket, (future, command, deadline) in tuple(pending_services.items()):
            if future.done():
                try:
                    response = future.result()
                    accepted = bool(response and (
                        response.success if command.name == "avoidance_backend" else response.accepted
                    ))
                    if accepted and command.name in {"navigation_mode", "avoidance_backend"}:
                        self._emit_result(ticket, command.name, True, response.message, final=True)
                    if not accepted:
                        message = response.message if response else "机载服务无响应"
                        self._emit_result(
                            ticket, command.name, False, message, final=True
                        )
                except Exception as exc:
                    self._emit_result(
                        ticket,
                        command.name,
                        False,
                        f"机载服务调用异常: {exc}",
                        final=True,
                    )
                pending_services.pop(ticket, None)
            elif now >= deadline:
                self._emit_result(
                    ticket,
                    command.name,
                    False,
                    "等待机载服务接收确认超时",
                    final=True,
                )
                pending_services.pop(ticket, None)
