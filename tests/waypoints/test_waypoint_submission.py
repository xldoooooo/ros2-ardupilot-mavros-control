"""提交前后复核只读取值，验证本地与适配航线的 Tag、坐标和寻码边界。"""

from dataclasses import replace

import pytest

from ground_station_core.config import INTERFACE_VERSION, TAG_SEARCH_PROTOCOL
from ground_station_core.models import (
    MotionGuardMode, VehicleSnapshot, WaypointFlightStrategy as Strategy, WaypointReferenceGenerator as Generator,
    WaypointTrackingController as Controller,
)
from ground_station_core.upstream.sequence import ExecutionPlan
from ground_station_core.waypoint_io import Route, RouteTag, Waypoint
from ground_station_core.waypoint_preflight import inspection_error
from ground_station_core.waypoint_submission import SubmissionSettings, prepare_inspection, prepare_waypoints


_POINT = Waypoint(1., 2., 1., 0., is_calibration=True, calibration_tag_id=7)
_TAG = RouteTag(1., 2., 0., 0., .2)
_LIVE = VehicleSnapshot(
    onboard_available=True, interface_version=INTERFACE_VERSION, tag_search_protocol=TAG_SEARCH_PROTOCOL,
)


def _unexpected():
    pytest.fail("拒绝或无需复核时不应读取后续选项")


def test_preparation_preserves_first_error_and_lazy_lookups():
    """错误点优先于寻码，寻码协议优先于读取活动 Tag 表。"""
    with pytest.raises(ValueError, match="校准点仅支持 odom"):
        prepare_waypoints(
            (_POINT,), replace(_LIVE, navigation_frame="map"), strategy=Strategy.STRAIGHT, local_coordinates=False,
            read_search=_unexpected, read_route=_unexpected,
        )
    with pytest.raises(ValueError, match="自动寻码协议不兼容"):
        prepare_waypoints(
            (_POINT,), replace(_LIVE, tag_search_protocol=0), strategy=Strategy.STRAIGHT, local_coordinates=False,
            read_search=lambda: True, read_route=_unexpected,
        )
    with pytest.raises(ValueError, match="航线缺少 Tag"):
        prepare_waypoints(
            (_POINT,), _LIVE, strategy=Strategy.STRAIGHT, local_coordinates=False,
            read_search=lambda: True, read_route=lambda: Route((_POINT,), {3: _TAG}),
        )


def test_tag_snapshot_is_checked_only_for_real_hardware_and_before_manual_search():
    route = Route((_POINT,), {7: _TAG})
    request = prepare_waypoints(
        route.waypoints, _LIVE, strategy=Strategy.STRAIGHT, local_coordinates=False,
        read_search=lambda: True, read_route=lambda: route,
    )
    assert request.options(
        simulation=False, mode="hardware", read_route=lambda: route, manual_search=None,
    ) == {"route_tags": {7: _TAG}, "tag_search": True}
    route.tags[7] = _TAG._replace(x=5.)
    assert request.route_tags == ((7, _TAG),)
    with pytest.raises(ValueError, match="航线或实机会话已变化"):
        request.options(simulation=False, mode="hardware", read_route=lambda: route, manual_search=_unexpected)
    with pytest.raises(ValueError, match="航线或实机会话已变化"):
        request.options(simulation=False, mode="none", read_route=_unexpected, manual_search=_unexpected)
    assert request.options(
        simulation=True, mode="simulation", read_route=_unexpected, manual_search=None,
    ) == {"tag_search": True}


@pytest.mark.parametrize(("frame", "expected"), [("map", {"local_coordinates": True}), ("odom", {})])
def test_return_does_not_inherit_editor_geometry_or_search(frame, expected):
    values = ((1., 2., 1., 0.),)
    request = prepare_waypoints(
        values, replace(_LIVE, navigation_frame=frame), strategy=Strategy.STRAIGHT, local_coordinates=True,
        read_search=lambda: True, read_route=lambda: Route((_POINT,), {7: _TAG}),
    )
    assert request.points == (Waypoint(*values[0]),)
    assert request.options(
        simulation=False, mode="hardware", read_route=_unexpected, manual_search=_unexpected,
    ) == expected


def test_only_active_editor_route_or_local_inspection_can_supply_tags():
    other = Route((_POINT._replace(x=3.),), {7: _TAG})
    request = prepare_waypoints(
        (_POINT,), _LIVE, strategy=Strategy.STRAIGHT, local_coordinates=False,
        read_search=lambda: False, read_route=lambda: other,
    )
    assert not request.route_tags
    plan = ExecutionPlan(waypoints=(_POINT,), tag_search=True)
    assert prepare_inspection(plan, _LIVE, read_local_route=None) == plan
    local = prepare_inspection(plan, _LIVE, read_local_route=lambda: Route((_POINT,), {7: _TAG}))
    assert local == replace(plan, route_tags=((7, _TAG),))


def test_strategy_refusal_precedes_pair_warning():
    settings = SubmissionSettings(Strategy.AVOID, Generator.STEP_POSITION, Controller.POSITION_PD_DOB)
    assert settings.recommended_pair
    assert settings.refusal(_LIVE).startswith("机载避障尚未就绪")
    assert settings.refusal(replace(_LIVE, avoidance_ready=True)) == "避障必须使用连续参考和轨迹 PD+DOB。"
    experimental = SubmissionSettings(Strategy.STRAIGHT, Generator.STEP_POSITION, Controller.TRAJECTORY_PD_DOB)
    assert not experimental.recommended_pair and not experimental.refusal(_LIVE)


def test_path_capability_is_required_for_manual_and_inspection_submission():
    """手动提交和 03 巡检按同一参考配置复核连接能力。"""
    settings = SubmissionSettings(Strategy.STRAIGHT, Generator.PATH_FOLLOW, Controller.TRAJECTORY_PD_DOB)
    plan = ExecutionPlan(
        waypoints=(_POINT._replace(is_calibration=False),), strategy=settings.strategy,
        reference_generator=settings.generator, tracking_controller=settings.controller,
    )
    live = replace(_LIVE, connected=True)
    assert settings.recommended_pair
    assert "路径跟随协议不兼容" in settings.refusal(live)
    assert "路径跟随协议不兼容" in inspection_error(plan, live, simulation=True, tags={})
    valid = replace(live, path_follow_available=True)
    assert not settings.refusal(valid)
    assert not inspection_error(plan, valid, simulation=True, tags={})


def test_manual_and_inspection_reject_motion_guard_lock_changes():
    """同一批航点前后确认都使用起飞锁定值，与实时判据状态无关。"""
    settings = SubmissionSettings(Strategy.STRAIGHT, Generator.TRAPEZOIDAL_PROFILE, Controller.TRAJECTORY_PD_DOB)
    assert settings.motion_guard is MotionGuardMode.MONITOR
    plan = ExecutionPlan(
        waypoints=(_POINT._replace(is_calibration=False),), strategy=settings.strategy,
        reference_generator=settings.generator, tracking_controller=settings.controller,
    )
    locked = replace(_LIVE, connected=True, waypoint_configuration_locked=True,
                     locked_reference_generator=settings.generator, locked_tracking_controller=settings.controller,
                     locked_motion_guard=MotionGuardMode.OFF)
    assert "运动保护与起飞锁定值不一致" in settings.refusal(locked)
    assert "运动保护与起飞锁定值不一致" in inspection_error(plan, locked, simulation=True, tags={})
    assert not settings._replace(motion_guard=MotionGuardMode.OFF).refusal(locked)
    assert not inspection_error(replace(plan, motion_guard=MotionGuardMode.OFF), locked, simulation=True, tags={})
