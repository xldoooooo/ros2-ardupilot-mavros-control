"""将聚合遥测投影为只读状态、有限预览样本，以及当前连接的端点冲突和变化日志。"""

from __future__ import annotations

import threading
import time
from bisect import bisect_left
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, replace

from .config import INTERFACE_VERSION
from .event_log import EventLog
from .models import (
    CalibrationConfig, FlightMode, MotionGuardMode, MotionGuardState, VehicleSnapshot, WaypointFlightStrategy,
    WaypointReferenceGenerator, WaypointTrackingController,
)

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


def _guard_value(enum, value: int):
    """保留未知回读值，避免向操作者误报为仅监测或空闲。"""
    try:
        return enum(value)
    except ValueError:
        return value


@dataclass(frozen=True)
class _CalibrationReading:
    """同一份机载配置、诊断和接收时间一起替换与失效。"""
    config: CalibrationConfig | None = None
    error: str = ""
    warning: str = ""
    received_at: float = 0.0

    # 与机载 validate_calibration_task 的校准状态有效期一致。
    _STALE_SECONDS = 3.0

    def at(self, now: float) -> tuple[CalibrationConfig | None, str]:
        """超时撤销配置，保留明确的服务错误及该次读数的警告。"""
        age = now - self.received_at
        error = self.error or ("校准服务状态超时" if self.received_at and age > self._STALE_SECONDS else "")
        return (self.config if age <= self._STALE_SECONDS else None), error


class VehicleTelemetry:
    """将机载聚合状态转换为线程安全快照，并处理链路新鲜度。"""

    _STATUS_STALE_SECONDS = 2.5

    def __init__(
        self, source_id: str, client_instance: int = 0,
        observe_grant: Callable[[int, int], bool] | None = None,
    ) -> None:
        """创建权威快照及用于链路诊断的有界接收统计。"""
        self._source_id = source_id
        self._client_instance = client_instance
        self._observe_grant = observe_grant
        self._lock = threading.RLock()
        self._snapshot = VehicleSnapshot()
        self._calibration = _CalibrationReading()
        self._last_status_time = 0.0
        self._status_count = 0
        self._endpoint_conflict = False
        # 仅保留最近 1024 个本地单调时钟时间戳，足够覆盖数十秒 10 Hz 状态流。
        self._status_times: deque[float] = deque(maxlen=1024)
        # 预览只读最近几帧，避免两个独立的 10 Hz 定时器重复或跳过位姿。
        self._preview: deque[tuple[float, int, VehicleSnapshot]] = deque(maxlen=4)

    def _decode(
        self, message, mode, endpoint_conflict, line_interfaces_valid, tag_search_valid, path_interfaces_valid,
    ) -> VehicleSnapshot:
        """在锁外复制 ROS 值，不保留订阅对象或修改接收统计。"""
        generation = int(getattr(message, "lease_generation", 0))
        grant_sequence = int(getattr(message, "lease_grant_sequence", 0))
        client_instance = int(getattr(message, "lease_client_instance", 0))
        task_position = getattr(message, "task_position", message.position)
        task_velocity = getattr(message, "task_velocity", message.velocity)
        return VehicleSnapshot(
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
            path_follow_available=path_interfaces_valid and message.interface_version == INTERFACE_VERSION,
            waypoint_configuration_locked=bool(
                getattr(message, "waypoint_configuration_locked", False)
            ),
            locked_reference_generator=WaypointReferenceGenerator.from_value(
                getattr(message, "locked_reference_generator", 0)
            ),
            locked_tracking_controller=WaypointTrackingController.from_value(
                getattr(message, "locked_tracking_controller", 0)
            ),
            locked_motion_guard=_guard_value(MotionGuardMode, getattr(message, "locked_motion_guard", 0)),
            motion_guard_state=_guard_value(MotionGuardState, getattr(message, "motion_guard_state", 0)),
            motion_guard_detail=str(getattr(message, "motion_guard_detail", "")),
            avoidance_ready=bool(getattr(message, "avoidance_ready", False)),
            avoidance_state=int(getattr(message, "avoidance_state", 0)),
            avoidance_wait_remaining_seconds=float(
                getattr(message, "avoidance_wait_remaining_seconds", 0.0)
            ),
            avoidance_detail=str(getattr(message, "avoidance_detail", "")),
            lease_owner=message.lease_owner,
            lease_active=message.lease_active,
            lease_client_instance=client_instance,
            lease_generation=generation,
            lease_grant_sequence=grant_sequence,
            control_authority=(
                not endpoint_conflict
                and message.interface_version == INTERFACE_VERSION
                and message.lease_active
                and message.lease_owner == self._source_id
                and generation != 0
                and grant_sequence > 0
                and self._client_instance != 0
                and client_instance == self._client_instance
            ),
            active_command_sequence=message.active_command_sequence,
            active_command_source_id=str(getattr(message, "active_command_source_id", "")),
            active_command_lease_generation=int(getattr(message, "active_command_lease_generation", 0)),
            waypoint_index=message.waypoint_index,
            waypoint_count=message.waypoint_count,
            waypoint_arrival_failure_count=message.waypoint_arrival_failure_count,
            vehicle_abnormal=message.vehicle_abnormal,
            vehicle_abnormal_reason=message.vehicle_abnormal_reason,
            pose_age_seconds=getattr(message, "pose_age_seconds", -1.0),
            velocity_age_seconds=getattr(message, "velocity_age_seconds", -1.0),
            pose_timeout_seconds=getattr(message, "pose_timeout_seconds", 0.0),
            home_altitude_received=getattr(message, "home_altitude_received", False),
            origin_confirmed=getattr(message, "origin_confirmed", False),
            origin_pending=getattr(message, "origin_pending", False),
            origin_height_tolerance_m=getattr(message, "origin_height_tolerance_m", 0.0),
            external_z=getattr(message, "external_z", float("nan")),
            height_ready=getattr(message, "height_ready", False),
            guid_options=getattr(message, "guid_options", -1),
            mot_thst_hover=getattr(message, "mot_thst_hover", float("nan")),
            minimum_takeoff_z=getattr(message, "minimum_takeoff_z", float("nan")),
            maximum_takeoff_z=getattr(message, "maximum_takeoff_z", float("nan")),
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

    def update(
        self, message, *, line_interfaces_valid: bool = False, tag_search_valid: bool = False,
        stick_available: bool = False,
        path_interfaces_valid: bool = False,
    ) -> None:
        """用一条 ControlStatus 原子替换完整快照。"""
        mode = _REMOTE_MODE_MAP.get(int(message.control_mode), FlightMode.IDLE)
        with self._lock:
            endpoint_conflict = self._endpoint_conflict
        snapshot = self._decode(
            message, mode, endpoint_conflict, line_interfaces_valid, tag_search_valid, path_interfaces_valid,
        )
        if stick_available:
            snapshot = replace(snapshot, stick_available=True)
        if snapshot.control_authority and not self._authorized(snapshot):
            snapshot = replace(snapshot, control_authority=False)
        stamp = getattr(getattr(message, "header", None), "stamp", None)
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec if stamp else 0
        with self._lock:
            # 锁内取时，保证并发回调按写入顺序排列，供刷新时二分查找。
            received_at = time.monotonic()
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

    def observe_calibration(self, status, expected_version: str, publisher_count: Callable[[], int]) -> None:
        """先检查版本和配置完整度，仅对有效候选查询发布者唯一性。"""
        config = None
        error = warning = ""
        if status.interface_version != expected_version:
            error = "校准服务接口版本不兼容"
        elif not status.service_available:
            error = "校准服务报告不可用"
        elif not status.service_instance_id or not status.config_fingerprint or status.window_size <= 0:
            warning = "校准服务配置不完整"
        elif publisher_count() != 1:
            error = "校准状态发布者不唯一或已离线"
        else:
            config = CalibrationConfig(
                frozenset(status.configured_tag_ids), status.window_size,
                status.tag_search_protocol,
            )
            if getattr(status, "application_state_text", "") == "unknown":
                warning = "校准应用结果未知"
        self.update_calibration(config, error, warning)

    def update_calibration(self, config: CalibrationConfig | None, error: str = "", warning: str = "") -> None:
        """允许无效或冲突的状态立即撤销上次配置。"""
        with self._lock:
            self._calibration = _CalibrationReading(config, error, warning, time.monotonic())

    def mark_disconnected(self) -> None:
        """本地仿真清理后立即清除旧机载/飞控连接状态。"""
        with self._lock:
            self._endpoint_conflict = False
            self._snapshot = VehicleSnapshot()
            self._calibration = _CalibrationReading()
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

    def _authorized(self, snapshot: VehicleSnapshot) -> bool:
        """释放和申请回执可先于下一帧遥测到达，使用缓存前需复核授权次序。"""
        return snapshot.control_authority and (
            self._observe_grant is None
            or self._observe_grant(snapshot.lease_grant_sequence, snapshot.lease_generation)
        )

    def captured_grant(self) -> int:
        """只绑定输入时最后确认的持权期。发送前仍须以新鲜快照复核。"""
        with self._lock:
            snapshot = self._snapshot
        return snapshot.lease_generation if self._authorized(snapshot) else 0

    def snapshot(self) -> VehicleSnapshot:
        """返回快照；状态话题超时后不继续显示虚假的连接或控制权。"""
        with self._lock:
            snapshot = self._snapshot
            last_status_time = self._last_status_time
            calibration = self._calibration
            now = time.monotonic()
            # 五秒频率只需要首尾和数量。保留完整历史给 observation()。
            first = bisect_left(self._status_times, now - 5.0)
            count = len(self._status_times) - first
            span = last_status_time - self._status_times[first] if count >= 2 else 0.0
        status_age = max(0.0, now - last_status_time) if last_status_time else 0.0
        status_rate = (count - 1) / span if span > 0.0 else 0.0
        config, error = calibration.at(now)
        # 冻结快照的实例字段均为构造参数。复制一份再合并读时状态，避免逐字段反射和超时后二次构造。
        values = vars(snapshot).copy()
        values.update(
            control_authority=self._authorized(snapshot),
            status_rate_hz=status_rate,
            status_age_seconds=status_age,
            calibration_service_error=error,
            calibration_service_warning=calibration.warning,
            calibration_config=config,
        )
        if snapshot.onboard_available and status_age > self._STATUS_STALE_SECONDS:
            values.update(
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
                path_follow_available=False,
                motion_guard_state=MotionGuardState.IDLE,
                motion_guard_detail="",
                navigation_ready=False,
            )
        return VehicleSnapshot(**values)


class StatusMonitor:
    """每次连接单独累计连续冲突次数及日志基准，不继承前一个域的发现瞬态。"""

    def __init__(self, telemetry: VehicleTelemetry, events: EventLog):
        self._telemetry = telemetry
        self._events = events
        self._duplicates = 0
        self._previous = VehicleSnapshot()

    def observe_publishers(self, count: int) -> None:
        """先修正冲突与持权状态，供同一轮的日志、租约和命令门控依次读取。"""
        self._duplicates = self._duplicates + 1 if count > 1 else 0
        self._telemetry.set_endpoint_conflict(self._duplicates >= _ENDPOINT_CONFLICT_OBSERVATIONS)
        current = self._telemetry.snapshot()
        log_status_transitions(self._events, self._previous, current)
        self._previous = current


def log_status_transitions(
    events: EventLog, previous: VehicleSnapshot, current: VehicleSnapshot
) -> None:
    """在 ROS 源端将关键权威状态变化转换为已分级日志事件。"""
    if previous.onboard_available != current.onboard_available:
        if current.onboard_available:
            events.info(
                "onboard",
                f"机载控制服务已发现，接口版本 {current.interface_version or '--'}",
            )
        else:
            events.warn("onboard", "机载状态超时，连接已标记为不可用")
    if (
        current.interface_version
        and current.interface_version != INTERFACE_VERSION
        and current.interface_version != previous.interface_version
    ):
        events.error(
            "onboard",
            f"接口版本不兼容：地面站 {INTERFACE_VERSION} / "
            f"机载端 {current.interface_version}",
        )
    if previous.connected != current.connected:
        if current.connected:
            events.info("flight-controller", "飞控链路已连接")
        else:
            events.warn("flight-controller", "飞控链路已断开")
    if previous.control_authority != current.control_authority:
        if current.control_authority:
            events.info("lease", "已获得机载控制权")
        else:
            owner = current.lease_owner or "无"
            events.warn("lease", f"已失去机载控制权（当前持有者：{owner}）")
    if previous.endpoint_conflict != current.endpoint_conflict:
        if current.endpoint_conflict:
            events.error(
                "ros",
                "检测到多个 /onboard_control/status 发布者，已停止全部控制传输",
            )
        else:
            events.info("ros", "机载状态发布者冲突已解除")
    if current.onboard_available and (
        not previous.onboard_available
        or (previous.navigation_frame, previous.navigation_ready, previous.navigation_detail)
        != (current.navigation_frame, current.navigation_ready, current.navigation_detail)
    ):
        message = f"任务坐标系 {current.navigation_frame} · {current.navigation_detail or ('定位已就绪' if current.navigation_ready else '定位未就绪')}"
        if current.navigation_ready and not current.navigation_detail.startswith("Odin 告警"):
            events.info("navigation", message)
        else:
            events.warn("navigation", message)
    if previous.armed != current.armed:
        if current.armed:
            events.warn("flight-controller", "飞行器已武装")
        else:
            events.info("flight-controller", "飞行器已解除武装")
    if previous.active_mode is not current.active_mode:
        if current.active_mode is FlightMode.FAILSAFE:
            events.error("onboard", "机载控制进入失联保护模式")
        else:
            events.info("onboard", f"控制模式：{current.active_mode.value}")
    if not previous.setpoint_conflict and current.setpoint_conflict:
        events.error("onboard", "检测到姿态 setpoint 多发布者冲突")
    if (
        current.failsafe_reason
        and current.failsafe_reason != previous.failsafe_reason
    ):
        events.error("onboard", f"失联保护原因：{current.failsafe_reason}")
    if current.status_message and current.status_message != previous.status_message:
        events.debug("onboard", current.status_message)
    # 空闲、未武装时仍保留计数供工程面板观察，但不把普通桌面调度抖动
    # 逐次升级为 WARN；控制器工作或飞机已武装时继续完整告警。
    if (
        current.deadline_miss_count > previous.deadline_miss_count
        and (current.controller_active or current.armed)
    ):
        events.warn(
            "controller",
            f"控制周期超期累计 {current.deadline_miss_count} 次，"
            f"最大抖动 {current.max_jitter_ms:.3f} ms",
        )
