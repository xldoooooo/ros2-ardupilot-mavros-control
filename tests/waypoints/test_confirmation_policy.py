"""人工航点确认只比较连接与执行快照。无需界面、ROS 客户端或真实时钟。"""

import subprocess
import sys
from dataclasses import FrozenInstanceError, replace
from pathlib import Path

import pytest

from ground_station_core.config import INTERFACE_VERSION
from ground_station_core.models import (
    CalibrationConfig, FlightMode, MotionGuardMode, VehicleSnapshot, WaypointFlightStrategy as Strategy,
    WaypointReferenceGenerator as Generator, WaypointTrackingController as Controller,
)
from ground_station_core.upstream.sequence import ExecutionPlan
from ground_station_core.waypoint_confirmation import ManualConfirmation, WaypointSession
from ground_station_core.waypoint_io import RouteTag, Waypoint
from ground_station_core.waypoint_preflight import inspection_error


def test_no_ui_or_ros_modules_are_loaded():
    """验证干净解释器可独立加载，其他测试提前导入 Qt 不应影响判断。"""
    subprocess.run([sys.executable, "-B", "-c", """
import sys
from ground_station_core.waypoint_confirmation import ManualConfirmation
from ground_station_core.waypoint_preflight import inspection_error, waypoint_errors
from ground_station_core.waypoint_submission import validate_route_tags, validate_tag_search, validate_waypoint_task
assert not set(sys.modules).intersection({
    "PySide6", "rclpy", "ground_station_core.qt_ui", "ground_station_core.ros_controller",
    "ground_station_core.waypoint_preview", "ground_station_core.route_tag_upload",
})
"""], cwd=Path(__file__).resolve().parents[2], check=True)


@pytest.fixture
def intent():
    return ManualConfirmation(
        WaypointSession("client", 7, "hardware", True, connection_generation=1, lease_generation=41, client_instance=8),
        VehicleSnapshot(
            control_authority=True, lease_active=True, lease_owner="client", lease_generation=41, active_mode=FlightMode.HOVER,
            active_command_source_id="client", active_command_sequence=17, active_command_lease_generation=41,
        ),
        (Waypoint(1., 2., 3., 0.),),
        (Strategy.STRAIGHT, Generator.TRAPEZOIDAL_PROFILE, Controller.TRAJECTORY_PD_DOB, MotionGuardMode.ENFORCE),
    )


@pytest.mark.parametrize("field", ["client_instance", "connection_generation", "lease_generation"])
def test_simulation_confirmation_requires_complete_authority(intent, field):
    session = replace(intent.session, mode="simulation", **{field: None})
    with pytest.raises(ValueError, match="有效控制权"):
        session.confirmed_options(intent.snapshot)


def _reject(intent, snapshot=None, **changes):
    current = dict(
        session=intent.session, same_client=True, points=intent.points, selected=intent.configuration,
        waypoint_send=True,
    )
    return intent.rejection(snapshot or intent.snapshot, **(current | changes))


@pytest.mark.parametrize("change", [
    {"source_id": "other"}, {"domain_id": None}, {"mode": "simulation"}, {"active": False},
    {"connection_generation": 2}, {"client_instance": 9}, {"lease_generation": 42}, {"session_id": "other"},
])
def test_session_identity_precedes_authority_and_payload(intent, change):
    assert _reject(intent, replace(intent.snapshot, control_authority=False),
                   session=replace(intent.session, **change), points=()) == "连接会话已改变"
    assert _reject(intent, same_client=False) == "连接会话已改变"


@pytest.mark.parametrize(("change", "reason"), [
    ({"control_authority": False}, "控制权已改变"),
    ({"lease_owner": "other"}, "控制权已改变"),
    ({"lease_active": False}, "控制权已改变"),
    ({"lease_generation": 42}, "控制权已改变"),
    ({"navigation_frame": "map"}, "导航坐标系或地图已改变"),
    ({"navigation_map": "zone"}, "导航坐标系或地图已改变"),
    ({"active_mode": FlightMode.LAND}, "当前飞行任务已改变"),
    ({"active_command_sequence": 18}, "当前飞行任务已改变"),
    ({"active_command_source_id": "other"}, "当前飞行任务已改变"),
    ({"active_command_lease_generation": 40}, "当前飞行任务已改变"),
    ({"flight_strategy": Strategy.LINE_FOLLOW}, "航点配置已改变"),
    ({"locked_reference_generator": Generator.TRAPEZOIDAL_PROFILE}, "航点配置已改变"),
    ({"locked_tracking_controller": Controller.TRAJECTORY_PD_DOB}, "航点配置已改变"),
    ({"locked_motion_guard": MotionGuardMode.OFF}, "航点配置已改变"),
    ({"waypoint_configuration_locked": True}, "航点配置已改变"),
])
def test_snapshot_changes_take_priority_over_availability(intent, change, reason):
    assert _reject(intent, replace(intent.snapshot, **change), waypoint_send=False) == reason


def test_configuration_comparison_includes_both_old_and_new_locks(intent):
    """未锁定时允许本地和机载不同；已锁定时要求一致，即使没有发生过切换。"""
    assert _reject(intent) is None
    locked = replace(intent.snapshot, waypoint_configuration_locked=True)
    assert _reject(replace(intent, snapshot=locked)) == "航点配置已改变"
    matched = replace(locked, locked_reference_generator=intent.configuration[1],
                      locked_tracking_controller=intent.configuration[2], locked_motion_guard=intent.configuration[3])
    locked_intent = replace(intent, snapshot=matched)
    assert _reject(locked_intent) is None
    assert _reject(locked_intent, selected=(*intent.configuration[:3], MotionGuardMode.OFF)) == "航点配置已改变"
    assert _reject(locked_intent, replace(matched, waypoint_configuration_locked=False)) == "航点配置已改变"
    other = (Strategy.LINE_FOLLOW, *intent.configuration[1:])
    assert _reject(intent, points=(), selected=other, waypoint_send=False) == "航点列表已改变"
    assert _reject(intent, selected=other, waypoint_send=False) == "航点配置已改变"
    assert _reject(intent, waypoint_send=False) == "当前飞行状态不允许发送航点"


def test_movement_does_not_invalidate_a_frozen_confirmation(intent):
    moved = replace(intent.snapshot, x=1., yaw=2., task_to_local=(1, 2, 3, 0, 0, 0, 1))
    assert _reject(intent, moved) is None
    with pytest.raises(FrozenInstanceError):
        intent.points = ()
    with pytest.raises(FrozenInstanceError):
        intent.session.domain_id = 9


def test_inspection_uses_live_tag_table_and_preserves_error_order():
    """执行副本中的首次确认记录不能覆盖再次检查时的活动表。"""
    point = Waypoint(0., 0., 0., 0., is_calibration=True, calibration_tag_id=7)
    tag = RouteTag(0., 0., 0., 0., .15)
    plan = ExecutionPlan(waypoints=(point,), route_tags=((7, tag),), tag_search=True)
    live = VehicleSnapshot(
        onboard_available=True, connected=True, interface_version=INTERFACE_VERSION,
        calibration_config=CalibrationConfig(frozenset({2}), 2, 1),
    )
    assert inspection_error(plan, live, simulation=False, tags={}) == (
        "03 巡检航点预检失败（2 项），未发送起飞请求："
        "航点 #1 · 本地高度 0.0 m 超出 [0.1, 50] m。；航点 #1 · 机载标记表中没有 Tag 7。"
    )
    valid = replace(plan, waypoints=(point._replace(z=1.),))
    assert not inspection_error(valid, live, simulation=False, tags={7: tag})
    assert inspection_error(valid, live, simulation=True, tags={7: tag}) == (
        "03 巡检航点预检失败（1 项），未发送起飞请求：自动寻码协议不兼容，仿真等待校准不支持自动寻码。"
    )
