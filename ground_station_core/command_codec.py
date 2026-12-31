"""装配单条地面命令。ROS 生成类型和取戳函数由发送线程提供，模块不创建通信实体。"""

from .config import COMMAND_TTL_MS, LINE_FOLLOW_PROTOCOL, TAG_SEARCH_PROTOCOL
from .models import CommandRequest, WaypointFlightStrategy
from .waypoint_io import normalize_waypoint


def _stamp_request(request, command: CommandRequest, source_id: str, send_stamp) -> None:
    """取一次实际发送戳，沿用入队时的票号和当前控制来源。"""
    request.stamp = send_stamp()
    request.source_id = source_id
    request.sequence = command.ticket
    request.lease_generation = command.lease_generation
    request.ttl_ms = COMMAND_TTL_MS


def motion_intent(message_type, command: CommandRequest, source_id: str, send_stamp):
    """运动增量使用消息头时间戳，保留四轴输入顺序。"""
    message = message_type()
    message.header.stamp = send_stamp()
    message.source_id = source_id
    message.sequence = command.ticket
    message.lease_generation = command.lease_generation
    message.ttl_ms = COMMAND_TTL_MS
    (
        message.velocity_delta.x,
        message.velocity_delta.y,
        message.velocity_delta.z,
        message.yaw_rate_delta,
    ) = (float(value) for value in command.argument)
    return message


def stick_intent(message_type, command: CommandRequest, source_id: str, send_stamp):
    """四轴均为归一化机体系输入，独立于经典按键增量。"""
    axes, start, _ = command.argument
    message = message_type()
    message.header.stamp = send_stamp()
    message.source_id = source_id
    message.sequence = command.ticket
    message.lease_generation = command.lease_generation
    message.start = start
    message.forward, message.left, message.up, message.yaw_left = map(float, axes)
    return message


def backend_request(request_type, command: CommandRequest):
    """独立后端只接收 SetBool，不使用飞行命令头。"""
    request = request_type()
    request.data = command.argument == "fpga"
    return request


def navigation_request(request_type, command: CommandRequest, source_id: str, send_stamp):
    """保留本次申请的导航模式。"""
    request = request_type()
    _stamp_request(request, command, source_id, send_stamp)
    request.mode = str(command.argument)
    return request


def origin_request(request_type, command: CommandRequest, source_id: str, send_stamp):
    """按纬度、经度、高度写入地理原点。"""
    request = request_type()
    _stamp_request(request, command, source_id, send_stamp)
    (
        request.origin.latitude,
        request.origin.longitude,
        request.origin.altitude,
    ) = (float(value) for value in command.argument)
    return request


def flight_request(request_type, command: CommandRequest, source_id: str, send_stamp):
    """起飞锁定四项航点配置，兼容原有的单一高度参数。"""
    codes = {
        "reboot_fcu": request_type.COMMAND_REBOOT_FCU,
        "takeoff": request_type.COMMAND_TAKEOFF,
        "land": request_type.COMMAND_LAND,
        "hover": request_type.COMMAND_HOVER,
        "cancel": request_type.COMMAND_CANCEL,
        "set_rates": request_type.COMMAND_CONFIGURE_RATES,
        "clear_abnormal": request_type.COMMAND_CLEAR_ABNORMAL,
    }
    if command.name not in codes:
        raise RuntimeError(f"未知命令: {command.name}")
    request = request_type()
    _stamp_request(request, command, source_id, send_stamp)
    request.command = codes[command.name]
    payload = command.argument
    if command.name == "takeoff" and isinstance(payload, dict):
        request.value = float(payload["altitude"])
        request.flight_strategy = int(payload["strategy"])
        if request.flight_strategy == WaypointFlightStrategy.LINE_FOLLOW:
            request.line_follow_protocol = LINE_FOLLOW_PROTOCOL
        request.reference_generator = int(payload["reference_generator"])
        request.tracking_controller = int(payload["tracking_controller"])
        request.motion_guard = int(payload.get("motion_guard", 0))
    else:
        request.value = float(payload or 0.0)
    return request


def waypoint_request(
    request_type, waypoint_type, command: CommandRequest, source_id: str, send_stamp, *, search_enabled: bool,
):
    """将已通过门控的航点副本编码为一次请求，保留照片、校准及独立寻码选项。"""
    payload = command.argument
    if isinstance(payload, dict):
        values = payload.get("waypoints", ())
        strategy = int(payload.get("strategy", 0))
        generator = int(payload.get("reference_generator", 0))
        tracking = int(payload.get("tracking_controller", 0))
        motion_guard = int(payload.get("motion_guard", 0))
        photo_nos = tuple(payload.get("photo_nos", ()))
    else:
        # 旧内部调用仅给航点列表，沿用直线、阶跃和位置跟踪。
        values = payload
        strategy = generator = tracking = motion_guard = 0
        photo_nos = ()
    request = request_type()
    if search_enabled:
        request.tag_search_protocol = TAG_SEARCH_PROTOCOL
    _stamp_request(request, command, source_id, send_stamp)
    request.flight_strategy = strategy
    if strategy == WaypointFlightStrategy.LINE_FOLLOW:
        request.line_follow_protocol = LINE_FOLLOW_PROTOCOL
    request.reference_generator = generator
    request.tracking_controller = tracking
    request.motion_guard = motion_guard
    request.coordinate_frame = (
        str(payload.get("coordinate_frame", "")) if isinstance(payload, dict) else ""
    )
    request.local_coordinates = (
        bool(payload.get("local_coordinates", False)) if isinstance(payload, dict) else False
    )
    for index, item in enumerate(values):
        point = normalize_waypoint(item)
        waypoint = waypoint_type()
        waypoint.position.x = point.x
        waypoint.position.y = point.y
        waypoint.position.z = point.z
        waypoint.yaw = point.yaw
        waypoint.has_photo_no = index < len(photo_nos)
        waypoint.photo_no = str(photo_nos[index]) if waypoint.has_photo_no else ""
        # 旧四项记录也显式写普通点默认值，不继承消息构造器的行为。
        waypoint.is_inspection = point.is_inspection
        waypoint.is_calibration = point.is_calibration
        waypoint.calibration_tag_id = point.calibration_tag_id
        waypoint.continue_window = point.continue_window
        request.waypoints.append(waypoint)
    return request
