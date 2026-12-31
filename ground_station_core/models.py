"""地面站薄客户端跨 GUI、ROS 与环境编排共享的不可变模型。"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum

from .config import INTERFACE_VERSION, LINE_FOLLOW_PROTOCOL, TAG_SEARCH_PROTOCOL


class FlightMode(str, Enum):
    """由机载状态消息报告、GUI 只读展示的控制模式。"""

    IDLE = "待机"
    TAKEOFF = "起飞"
    KEYBOARD = "键盘 PD+DOB"
    HOVER = "悬停 PD+DOB"
    WAYPOINT = "航点飞行"
    LAND = "降落"
    FAILSAFE = "失联保护"


class WaypointFlightStrategy(int, Enum):
    """起飞前锁定的机载航点策略；避障依赖规划桥的新鲜能力状态。"""

    STRAIGHT = 0
    AVOID = 1
    HOVER_ON_OBSTACLE = 2
    LINE_FOLLOW = 3

    @property
    def requires_avoidance(self) -> bool:
        """仅规划和遇障悬停需要机载避障就绪。"""
        return self in (WaypointFlightStrategy.AVOID, WaypointFlightStrategy.HOVER_ON_OBSTACLE)

    @property
    def label(self) -> str:
        """返回设置菜单与下拉框使用的中文名称。"""
        return {
            WaypointFlightStrategy.STRAIGHT: "直线飞行",
            WaypointFlightStrategy.AVOID: "自动避障",
            WaypointFlightStrategy.HOVER_ON_OBSTACLE: "遇到障碍悬停",
            WaypointFlightStrategy.LINE_FOLLOW: "巡线",
        }[self]

    @classmethod
    def from_value(cls, value: object) -> "WaypointFlightStrategy":
        """将任意整型/枚举值规范为已知策略，未知值回退为直线飞行。"""
        try:
            return cls(int(value))
        except (TypeError, ValueError):
            return cls.STRAIGHT


class WaypointReferenceGenerator(int, Enum):
    """航点命令生成方式；数值与 ExecuteWaypoints.srv 常量对齐。"""

    STEP_POSITION = 0
    SECOND_ORDER_FILTER = 1
    TRAPEZOIDAL_PROFILE = 2
    JERK_LIMITED_S_CURVE = 3
    PLANNER_TRAJECTORY = 4  # 仅用于机载实际参考回读，不作为上传输入。
    PATH_FOLLOW = 5  # 跟踪模式选项，复用起飞和航点上传的参考字段。

    @property
    def label(self) -> str:
        """返回航点实验下拉框使用的短标签。"""
        return {
            WaypointReferenceGenerator.STEP_POSITION: "位置阶跃（基线）",
            WaypointReferenceGenerator.SECOND_ORDER_FILTER: "二阶命令滤波",
            WaypointReferenceGenerator.TRAPEZOIDAL_PROFILE: "普通梯形速度",
            WaypointReferenceGenerator.JERK_LIMITED_S_CURVE: "限 jerk S 曲线",
            WaypointReferenceGenerator.PLANNER_TRAJECTORY: "规划器带时间轨迹",
            WaypointReferenceGenerator.PATH_FOLLOW: "路径跟随",
        }[self]

    @classmethod
    def from_value(cls, value: object) -> "WaypointReferenceGenerator":
        """把界面/调用值规范为已知方法，未知值安全回退到既有基线。"""
        try:
            return cls(int(value))
        except (TypeError, ValueError):
            return cls.STEP_POSITION


class WaypointTrackingController(int, Enum):
    """航点跟踪控制方式；两项仍复用唯一机载 DobController。"""

    POSITION_PD_DOB = 0
    TRAJECTORY_PD_DOB = 1

    @property
    def label(self) -> str:
        """返回航点实验下拉框使用的短标签。"""
        return {
            WaypointTrackingController.POSITION_PD_DOB: "位置 PD+DOB（基线）",
            WaypointTrackingController.TRAJECTORY_PD_DOB: "轨迹 PD+DOB",
        }[self]

    @classmethod
    def from_value(cls, value: object) -> "WaypointTrackingController":
        """把界面/调用值规范为已知控制器，未知值回退到既有基线。"""
        try:
            return cls(int(value))
        except (TypeError, ValueError):
            return cls.POSITION_PD_DOB


class MotionGuardMode(int, Enum):
    """直线和巡线共用的运动保护设置，协议零值仅监测。"""

    MONITOR = 0
    OFF = 1
    ENFORCE = 2

    @property
    def label(self) -> str:
        return {
            MotionGuardMode.MONITOR: "仅监测",
            MotionGuardMode.OFF: "关闭",
            MotionGuardMode.ENFORCE: "正式启用",
        }[self]

    @property
    def description(self) -> str:
        """确认和状态回读都要明确是否会干预飞行。"""
        return {
            MotionGuardMode.MONITOR: "仅监测（不干预）",
            MotionGuardMode.OFF: "关闭",
            MotionGuardMode.ENFORCE: "正式启用（可制动）",
        }[self]


def motion_guard_error(strategy: int, motion_guard: int, snapshot: VehicleSnapshot | None = None) -> str:
    """仅直线和巡线允许选择保护模式，已锁定时不接受不同的配置。"""
    # 布尔 true 的整数值等于 OFF，必须在转换前拒绝。
    if isinstance(motion_guard, bool) or not isinstance(motion_guard, int) or motion_guard not in tuple(MotionGuardMode):
        return "运动保护模式无效，请明确选择关闭、仅监测或正式启用。"
    if (strategy not in (WaypointFlightStrategy.STRAIGHT, WaypointFlightStrategy.LINE_FOLLOW)
            and motion_guard != MotionGuardMode.MONITOR):
        return "运动保护仅支持直线飞行和巡线，避障策略须保留默认值。"
    if snapshot and snapshot.waypoint_configuration_locked and snapshot.locked_motion_guard != motion_guard:
        return "运动保护与起飞锁定值不一致，请核对机载配置。"
    return ""


class MotionGuardState(int, Enum):
    """机载判据阶段，须结合锁定模式判断是否真的在制动。"""

    IDLE = 0
    NORMAL = 1
    SUSPECT = 2
    BRAKING = 3
    RECOVERING = 4


@dataclass(frozen=True)
class AvoidanceBackendSnapshot:
    """独立可选避障管理器状态，不属于公共飞行协议。"""

    manager_available: bool = False
    backend: str = "cpu"
    available: bool = False
    ready: bool = False
    error: str = "未发现可选后端管理器，使用 CPU 默认链路"
    source: str = "cpu"
    age_seconds: float = float("inf")


@dataclass(frozen=True)
class CalibrationConfig:
    """本次实机会话中校准服务发布的只读配置。"""

    tag_ids: frozenset[int]
    window_size: int
    search_protocol: int


@dataclass(frozen=True)
class VehicleSnapshot:
    """来自机载聚合状态接口的飞行器、租约和控制诊断快照。"""

    onboard_available: bool = False
    interface_version: str = ""
    connected: bool = False
    armed: bool = False
    on_ground: bool = False
    reboot_in_progress: bool = False
    calibration_active: bool = False
    calibration_job_id: str = ""
    calibration_detail: str = ""
    tag_search_protocol: int = 0  # 本地消息、请求与机载声明共同确认的能力。
    tag_search_id: int = -1
    tag_search_seen: bool = False
    tag_search_phase: str = "idle"
    tag_search_offset_m: float = 0.0
    tag_search_limit_m: float = 0.0
    tag_search_detail: str = ""
    autopilot_mode: str = ""
    navigation_frame: str = "odom"
    navigation_ready: bool = True
    navigation_detail: str = ""
    navigation_map: str = ""
    task_position: tuple[float, float, float] | None = None
    task_velocity: tuple[float, float, float] | None = None
    task_yaw: float | None = None
    # Translation and quaternion map task coordinates into the FCU local frame.
    task_to_local: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    yaw: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    roll: float = 0.0
    pitch: float = 0.0
    battery_valid: bool = False
    battery_voltage: float = 0.0
    battery_current: float = 0.0
    battery_percentage: float = 0.0
    status_rate_hz: float = 0.0
    status_age_seconds: float = 0.0
    local_position_valid: bool = False
    active_mode: FlightMode = FlightMode.IDLE
    controller_active: bool = False
    target_x: float = 0.0
    target_y: float = 0.0
    target_z: float = 0.0
    target_yaw: float = 0.0
    target_vx: float = 0.0
    target_vy: float = 0.0
    target_vz: float = 0.0
    target_ax: float = 0.0
    target_ay: float = 0.0
    target_az: float = 0.0
    target_yaw_rate: float = 0.0
    active_reference_generator: WaypointReferenceGenerator = (
        WaypointReferenceGenerator.STEP_POSITION
    )
    active_tracking_controller: WaypointTrackingController = (
        WaypointTrackingController.POSITION_PD_DOB
    )
    reference_phase: int = 0
    flight_strategy: WaypointFlightStrategy = WaypointFlightStrategy.STRAIGHT
    line_follow_protocol: int = 0  # 本地接口与机载状态共同确认的协议号，0 表示未确认。
    line_follow_detail: str = ""
    path_follow_available: bool = False  # 两端协议和本地消息、服务均支持路径跟随。
    waypoint_configuration_locked: bool = False
    locked_reference_generator: WaypointReferenceGenerator = WaypointReferenceGenerator.STEP_POSITION
    locked_tracking_controller: WaypointTrackingController = WaypointTrackingController.POSITION_PD_DOB
    locked_motion_guard: MotionGuardMode | int = MotionGuardMode.MONITOR
    motion_guard_state: MotionGuardState | int = MotionGuardState.IDLE
    motion_guard_detail: str = ""
    avoidance_ready: bool = False
    avoidance_state: int = 0
    avoidance_wait_remaining_seconds: float = 0.0
    avoidance_detail: str = ""
    lease_owner: str = ""
    lease_active: bool = False
    lease_client_instance: int = 0
    lease_generation: int = 0
    lease_grant_sequence: int = 0
    control_authority: bool = False
    stick_available: bool = False  # 当前连接已发现独立的双杆接收端。
    active_command_sequence: int = 0
    active_command_source_id: str = ""
    active_command_lease_generation: int = 0
    waypoint_index: int = 0
    waypoint_count: int = 0
    waypoint_arrival_failure_count: int = 0
    vehicle_abnormal: bool = False
    vehicle_abnormal_reason: str = ""
    # 机载端在同一状态周期判定的自检证据。负年龄表示没有有效观测。
    pose_age_seconds: float = -1.0
    velocity_age_seconds: float = -1.0
    pose_timeout_seconds: float = 0.0
    home_altitude_received: bool = False
    origin_confirmed: bool = False
    origin_pending: bool = False
    origin_height_tolerance_m: float = 0.0
    external_z: float = float("nan")
    height_ready: bool = False
    guid_options: int = -1
    mot_thst_hover: float = float("nan")
    minimum_takeoff_z: float = float("nan")
    maximum_takeoff_z: float = float("nan")
    message_rates_configured: bool = False
    thrust_mode_verified: bool = False
    hover_throttle: float = 0.0
    endpoint_conflict: bool = False
    setpoint_conflict: bool = False
    failsafe_reason: str = ""
    status_message: str = ""
    control_rate_hz: float = 0.0
    max_jitter_ms: float = 0.0
    deadline_miss_count: int = 0
    calibration_config: CalibrationConfig | None = None
    calibration_service_error: str = ""
    calibration_service_warning: str = ""

    @property
    def flight_active(self) -> bool:
        """包括已开始起飞但尚未解锁的阶段。返回假仍需核对连接与落地证据。"""
        return self.armed or self.controller_active or self.active_mode is not FlightMode.IDLE

    def tag_search_error(self) -> str:
        """只有主动请求额外移动的校准任务需要检查此能力。"""
        if not self.onboard_available or self.endpoint_conflict:
            return "无法确认机载自动寻码能力，请检查连接和状态发布者"
        if self.interface_version != INTERFACE_VERSION or self.tag_search_protocol != TAG_SEARCH_PROTOCOL:
            return (f"自动寻码协议不兼容，请核对两端飞行接口 {INTERFACE_VERSION} 和机载能力。"
                    "普通仿真等待不支持寻码，关闭自动寻码可沿用原校准流程")
        return ""

    def path_follow_error(self) -> str:
        """路径跟随需确认在线机载能力和本地消息、服务版本。"""
        if not self.onboard_available or self.endpoint_conflict:
            return "无法确认机载路径跟随能力，请检查连接和状态发布者"
        if self.interface_version != INTERFACE_VERSION or not self.path_follow_available:
            return "路径跟随协议不兼容，请同步更新两端飞行接口"
        return ""

    def strategy_error(self, strategy: WaypointFlightStrategy) -> str:
        """返回策略准入原因，巡线的视觉降级仅展示，不影响普通直线跟踪。"""
        if strategy is WaypointFlightStrategy.LINE_FOLLOW:
            if not self.onboard_available:
                return "尚未收到有效机载巡线能力状态"
            if self.interface_version != INTERFACE_VERSION:
                return f"巡线协议不兼容，飞行接口需要 {INTERFACE_VERSION}，机载上报 {self.interface_version or '未知'}"
            if self.line_follow_protocol != LINE_FOLLOW_PROTOCOL:
                return "巡线协议不兼容，请同步更新两端的飞行消息和服务接口"
        if strategy.requires_avoidance and not self.avoidance_ready:
            return "机载避障尚未就绪：" + (self.avoidance_detail or "等待规划器、点云和坐标对齐")
        return ""

    @property
    def active_command_identity(self) -> tuple[str, int, int]:
        """任务受理身份独立于当前持权人，换权后的同号指令不可混用。"""
        return self.active_command_source_id, self.active_command_lease_generation, self.active_command_sequence

    @property
    def task_pose(self) -> tuple[float, float, float, float]:
        """Return task coordinates, retaining local odom defaults for older callers."""
        position = self.task_position or (self.x, self.y, self.z)
        yaw = self.yaw if self.task_yaw is None else self.task_yaw
        return (*position, yaw)

    @property
    def task_velocity_values(self) -> tuple[float, float, float]:
        """Return task velocity or the equivalent local odom velocity."""
        return self.task_velocity or (self.vx, self.vy, self.vz)


@dataclass(frozen=True)
class CommandRequest:
    """从 GUI 投递给地面站 ROS 客户端线程的高层请求。"""

    ticket: int
    name: str
    argument: object = None
    # 仅本地核对确认时的坐标系和地图，不扩展 ROS 线协议。
    confirmed_navigation: tuple[str, str] | None = None
    # 命令可能在重连清队列之后才完成投递，仍须拒绝旧代次。
    connection_generation: int = 0
    # 仅测量本地排队，网络时间戳仍由发送端现场取得。
    queued_at: float | None = None
    # 用户最初发起命令时的持权代次，发送时不得替换。
    lease_generation: int = 0


@dataclass(frozen=True)
class CommandResult:
    """ROS 后台结果；航点字段原样保留机载可靠进度。"""

    sequence: int
    ticket: int
    command: str
    success: bool
    message: str
    final: bool = True
    waypoint_index: int = 0
    waypoint_count: int = 0
    # 仅机载可靠回执带来源与持权代次，供 LAND 等状态与遥测交叉核对。
    source_id: str = ""
    lease_generation: int = 0


@dataclass(frozen=True)
class VideoServiceSnapshot:
    """独立视频服务的发现地址、媒体路径和带新鲜度的运行快照。"""

    service_available: bool = False
    interface_version: str = ""
    running: bool = False
    state: str = "unavailable"
    rtsp_url: str = ""
    video_directory: str = ""
    image_directory: str = ""
    current_video_path: str = ""
    last_video_path: str = ""
    last_image_path: str = ""
    last_error: str = ""
    age_seconds: float = float("inf")


@dataclass(frozen=True)
class VideoCaptureEvent:
    """地面站按本地顺序消费的一条视频截图完成事件。"""

    event_sequence: int
    source_id: str
    command_sequence: int
    success: bool
    kind: int
    mission_sequence: int
    waypoint_index: int
    photo_no: str
    path: str
    message: str
    lease_generation: int = 0
