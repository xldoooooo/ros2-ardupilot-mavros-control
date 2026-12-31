"""核对飞行协议版本、ROS 源定义、实际生成类型与地面站消费的编码。"""

from __future__ import annotations

from xml.etree import ElementTree

import pytest

from ground_station_core.config import (
    INTERFACE_VERSION,
    LINE_FOLLOW_PROTOCOL,
    PROJECT_ROOT,
    TAG_SEARCH_PROTOCOL,
)
from ground_station_core.models import (
    MotionGuardMode,
    MotionGuardState,
    WaypointFlightStrategy,
    WaypointReferenceGenerator,
    WaypointTrackingController,
)


def test_protocol_version_is_synchronized_across_deployments() -> None:
    """地面站与包版本独立核对，机载运行值在 test_onboard_truthfulness 中回读。"""
    package_versions = {
        ElementTree.parse(PROJECT_ROOT / "src" / package / "package.xml")
        .getroot()
        .findtext("version")
        for package in ("guided_interfaces", "onboard_control", "guided_sim")
    }

    assert INTERFACE_VERSION == "3.12"
    assert package_versions == {"3.12.0"}


def test_ground_waypoint_codes_match_protocol() -> None:
    """按 3.12 协议约定核对地面枚举和能力号，防止两端同步误改。"""
    assert WaypointFlightStrategy.__members__ == {
        "STRAIGHT": 0, "AVOID": 1, "HOVER_ON_OBSTACLE": 2, "LINE_FOLLOW": 3,
    }
    assert WaypointReferenceGenerator.__members__ == {
        "STEP_POSITION": 0, "SECOND_ORDER_FILTER": 1, "TRAPEZOIDAL_PROFILE": 2,
        "JERK_LIMITED_S_CURVE": 3, "PLANNER_TRAJECTORY": 4, "PATH_FOLLOW": 5,
    }
    assert WaypointTrackingController.__members__ == {
        "POSITION_PD_DOB": 0, "TRAJECTORY_PD_DOB": 1,
    }
    assert MotionGuardMode.__members__ == {"MONITOR": 0, "OFF": 1, "ENFORCE": 2}
    assert MotionGuardState.__members__ == {
        "IDLE": 0, "NORMAL": 1, "SUSPECT": 2, "BRAKING": 3, "RECOVERING": 4,
    }
    assert LINE_FOLLOW_PROTOCOL == 1
    assert TAG_SEARCH_PROTOCOL == 1


@pytest.mark.parametrize("interface", ["ControlStatus", "FlightCommand", "ExecuteWaypoints"])
def test_waypoint_configuration_matches_generated_types(interface: str) -> None:
    """同查源定义与加载的 ROS 类，发现单侧改值或未重建的旧 overlay。"""
    from guided_interfaces.msg import ControlStatus
    from guided_interfaces.srv import ExecuteWaypoints, FlightCommand
    from rosidl_adapter.parser import parse_message_file, parse_service_file

    root = PROJECT_ROOT / "src" / "guided_interfaces"
    codes = {"LINE_FOLLOW_PROTOCOL": LINE_FOLLOW_PROTOCOL}
    for prefix, model in (
        ("STRATEGY", WaypointFlightStrategy),
        ("REFERENCE", WaypointReferenceGenerator),
        ("TRACKING", WaypointTrackingController),
        ("MOTION_GUARD", MotionGuardMode),
    ):
        codes.update({f"{prefix}_{item.name}": item.value for item in model})

    fields = ["flight_strategy", "line_follow_protocol"]
    if interface == "ControlStatus":
        source = parse_message_file("guided_interfaces", root / "msg/ControlStatus.msg")
        generated = ControlStatus
        fields.extend((
            "active_reference_generator", "locked_reference_generator",
            "active_tracking_controller", "locked_tracking_controller",
            "locked_motion_guard", "motion_guard_state",
        ))
        codes.update({f"GUARD_{state.name}": state.value for state in MotionGuardState})
    else:
        source = parse_service_file("guided_interfaces", root / "srv" / f"{interface}.srv").request
        generated = FlightCommand.Request if interface == "FlightCommand" else ExecuteWaypoints.Request
        fields.extend(("reference_generator", "tracking_controller", "motion_guard"))
        # 规划器轨迹只在执行中回读，不能作为请求方法。
        del codes["REFERENCE_PLANNER_TRAJECTORY"]
        assert not hasattr(generated, "REFERENCE_PLANNER_TRAJECTORY")
        assert all(item.name != "REFERENCE_PLANNER_TRAJECTORY" for item in source.constants)
        defaults = generated()
        assert (defaults.flight_strategy, defaults.reference_generator, defaults.tracking_controller) == (0, 0, 0)
        assert defaults.motion_guard == MotionGuardMode.MONITOR

    # 寻码按每次上传选择，起飞只锁定四项航点配置。
    if interface != "FlightCommand":
        codes["TAG_SEARCH_PROTOCOL"] = TAG_SEARCH_PROTOCOL
        fields.append("tag_search_protocol")

    declared = {item.name: item.value for item in source.constants}
    assert {key: declared[key] for key in codes} == codes
    assert {key: getattr(generated, key) for key in codes} == codes

    source_types = {field.name: str(field.type) for field in source.fields}
    loaded_types = generated.get_fields_and_field_types()
    for name in fields:
        assert source_types[name] == loaded_types[name] == "uint8", name

    if interface == "ControlStatus":
        assert source_types["motion_guard_detail"] == loaded_types["motion_guard_detail"] == "string"
        for name in ("home_altitude_received", "origin_confirmed", "origin_pending", "height_ready"):
            assert source_types[name] == "bool" and loaded_types[name] == "boolean", name
        for name in ("pose_age_seconds", "velocity_age_seconds", "pose_timeout_seconds",
                     "origin_height_tolerance_m", "external_z", "mot_thst_hover",
                     "minimum_takeoff_z", "maximum_takeoff_z"):
            assert source_types[name] == "float64" and loaded_types[name] == "double", name
        assert source_types["guid_options"] == loaded_types["guid_options"] == "int64"


def test_tracking_sample_preserves_guard_mode_and_state():
    """同周期回放能区分仅监测的制动判据与实际启用的制动。"""
    from rclpy.serialization import deserialize_message, serialize_message
    from rosidl_adapter.parser import parse_message_file

    from guided_interfaces.msg import TrackingSample

    source = parse_message_file("guided_interfaces", PROJECT_ROOT / "src/guided_interfaces/msg/TrackingSample.msg")
    declared = {field.name: str(field.type) for field in source.fields}
    for name in ("motion_guard", "motion_guard_state"):
        assert declared[name] == TrackingSample.get_fields_and_field_types()[name] == "uint8"
    assert declared["along_track_braking"] == "bool"
    sample = TrackingSample(motion_guard=2, motion_guard_state=3, along_track_braking=True)
    recovered = deserialize_message(serialize_message(sample), TrackingSample)
    assert (recovered.motion_guard, recovered.motion_guard_state) == (MotionGuardMode.ENFORCE, MotionGuardState.BRAKING)
    assert recovered.along_track_braking


@pytest.mark.parametrize("interface,field", [
    ("ControlStatus", "locked_motion_guard"), ("ControlStatus", "motion_guard_state"),
    ("ControlStatus", "motion_guard_detail"), ("FlightCommand", "motion_guard"), ("ExecuteWaypoints", "motion_guard"),
])
def test_mixed_guard_interfaces_rejected_before_connect(monkeypatch, interface, field):
    """旧版字段不可静默采用默认值，连接前指出混编的具体消息。"""
    from ground_station_core.ros_connection import require_flight_interfaces
    from guided_interfaces import msg, srv

    kind = msg.ControlStatus if interface == "ControlStatus" else getattr(srv, interface).Request
    fields = kind.get_fields_and_field_types().copy()
    del fields[field]
    monkeypatch.setattr(kind, "get_fields_and_field_types", staticmethod(lambda: fields))
    with pytest.raises(RuntimeError, match=rf"{interface}.*{field}"):
        require_flight_interfaces()


@pytest.mark.parametrize("interface", [
    "AcquireControl", "ControlStatus", "ControlHeartbeat", "FlightCommand", "ExecuteWaypoints",
    "MotionIntent", "SetGpsOrigin", "SetNavigationMode", "CommandResult", "VideoCapture", "VideoCaptureResult",
])
def test_lease_generation_is_explicit_on_the_wire(interface):
    """命令、续租、释放与回执都要使用机载签发的代次。"""
    from guided_interfaces import msg, srv
    from rosidl_adapter.parser import parse_message_file, parse_service_file

    root = PROJECT_ROOT / "src" / "guided_interfaces"
    fields = ["lease_generation"]
    if interface in ("ControlHeartbeat", "ControlStatus", "CommandResult", "MotionIntent",
                     "VideoCapture", "VideoCaptureResult"):
        source = parse_message_file("guided_interfaces", root / "msg" / f"{interface}.msg")
        generated = getattr(msg, interface)
        if interface == "ControlStatus":
            fields.extend(("lease_client_instance", "lease_grant_sequence", "active_command_lease_generation"))
            assert {f.name: str(f.type) for f in source.fields}["active_command_source_id"] == "string"
            assert generated.get_fields_and_field_types()["active_command_source_id"] == "string"
    else:
        service = parse_service_file("guided_interfaces", root / "srv" / f"{interface}.srv")
        source, generated = service.request, getattr(srv, interface).Request
        if interface == "AcquireControl":
            fields.extend(("client_instance", "cancel_acquire_sequence"))
            assert {f.name: str(f.type) for f in service.response.fields}["lease_generation"] == "uint64"
            assert srv.AcquireControl.Response.get_fields_and_field_types()["lease_generation"] == "uint64"
    declared = {f.name: str(f.type) for f in source.fields}
    for field in fields:
        assert declared[field] == generated.get_fields_and_field_types()[field] == "uint64"
        assert getattr(generated(), field) == 0
