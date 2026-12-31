"""手动起飞的航点警告只读、一次汇总，保留原有确认与准入。"""

from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QApplication, QMessageBox, QPlainTextEdit

from ground_station_core.models import (
    CalibrationConfig, WaypointFlightStrategy as Strategy, WaypointReferenceGenerator as Generator,
    WaypointTrackingController as Controller,
)
from ground_station_core.ros_controller import _VehicleStateStore
from ground_station_core.waypoint_io import Waypoint
from ground_station_core.waypoint_preflight import waypoint_errors
from tests.support.qt import (
    _close_window,
    _connect_simulation,
    _operational_snapshot,
    _window,
    _window_factory,
)

_POINT = Waypoint(0., 0., 1., 0.)
_CAL = _POINT._replace(is_calibration=True, calibration_tag_id=5)
_CONFIG = CalibrationConfig(frozenset({5, 6}), 2, 1)


def _errors(*points, **options):
    defaults = dict(
        snapshot=_operational_snapshot(armed=False), strategy=Strategy.STRAIGHT,
        generator=Generator.STEP_POSITION, controller=Controller.POSITION_PD_DOB,
        search=False, simulation=False, tags={},
    )
    return waypoint_errors(points, **(defaults | options))


def test_height_frame_and_uncertain_status():
    snapshot = _operational_snapshot(armed=False)
    assert not _errors(_POINT._replace(z=.1), _POINT._replace(z=50.))
    low = _POINT._replace(z=0.)
    mapped = replace(snapshot, navigation_frame="map", task_to_local=(0, 0, 1, 0, 0, 0, 1))
    assert not _errors(low, snapshot=mapped)
    assert len(_errors(_POINT._replace(z=50.), _CAL, snapshot=mapped)) == 2
    assert not _errors(low, snapshot=replace(mapped, navigation_ready=False))
    for unknown in (replace(snapshot, onboard_available=False), replace(snapshot, endpoint_conflict=True)):
        assert not _errors(low, _CAL, snapshot=unknown, search=True)
    assert not _errors(_CAL, search=True)
    assert not _errors(_POINT, search=True, simulation=True)
    assert len(_errors(_CAL, search=True, simulation=True)) == 1
    assert len(_errors(_CAL, _POINT._replace(x=float("nan")), strategy=Strategy.AVOID)) == 4


def test_calibration_window_and_route_overrides():
    snapshot = replace(_operational_snapshot(armed=False), calibration_config=_CONFIG)
    repeat = _CAL._replace(continue_window=True)
    second = repeat._replace(calibration_tag_id=6)
    third = repeat._replace(calibration_tag_id=7)
    errors = _errors(_CAL, second, _POINT, repeat, _CAL, third, snapshot=snapshot)
    assert len(errors) == 2 and "#4" in errors[0] and "#6" in errors[1]
    assert not _errors(_CAL, second, third, repeat, snapshot=snapshot,
                       tags=dict.fromkeys((5, 6, 7), Mock()))
    assert not _errors(_CAL, repeat, third, snapshot=snapshot, simulation=True)
    assert not _errors(_CAL, repeat, third)
    invalid = Mock()
    invalid.validate.side_effect = ValueError("尺寸非法")
    errors = _errors(_CAL, third, tags={5: invalid}, snapshot=snapshot)
    assert len(errors) == 2 and "Tag 7" in errors[0] and "尺寸非法" in errors[1]


def test_preflight_uses_only_the_current_simulation_calibration_source():
    snapshot = replace(_operational_snapshot(armed=False), calibration_config=_CONFIG)
    options = {"simulation": True, "snapshot": snapshot, "tags": {42: Mock()}}
    assert not _errors(_CAL, calibration_mode="timed", **options)
    assert "定时校准" in _errors(_CAL, search=True, calibration_mode="timed", **options)[0]
    assert "关闭校准" in _errors(_CAL, calibration_mode="off", **options)[0]
    assert "缺少 Tag 5" in _errors(_CAL, calibration_mode="multi", **options)[0]
    assert not _errors(_CAL, simulation=True, calibration_mode="multi", snapshot=snapshot)


def test_dictionary_preflight_checks_required_codes_with_old_and_new_services(monkeypatch):
    """新服务回传有效子集，旧服务含坏码，未使用的旧码都不应影响合法任务。"""
    good = _CAL._replace(calibration_tag_id=586)
    bad = _CAL._replace(calibration_tag_id=587)
    for ids in ({586, 587}, {586}, set()):
        snapshot = replace(_operational_snapshot(armed=False), calibration_config=CalibrationConfig(
            frozenset(ids), 2, 1,
        ))
        assert not _errors(_POINT, snapshot=snapshot)
        assert bool(_errors(good, snapshot=snapshot)) == (not ids)
        errors = _errors(bad, snapshot=snapshot)
        assert len(errors) == 1 and "36h11" in errors[0] and "587" in errors[0]
        assert not _errors(bad, snapshot=snapshot, simulation=True)
    monkeypatch.setattr("correction_service.tag_dictionary.dictionary_ids", lambda: range(0))
    assert not _errors(_POINT) and not _errors(good, simulation=True)
    assert "字典不可用" in _errors(good)[0]


def test_calibration_status_requires_one_publisher_and_revokes_previous_config():
    store = _VehicleStateStore("test")
    status = SimpleNamespace(
        interface_version="2", service_available=True, service_instance_id="server", config_fingerprint="ok",
        window_size=2, configured_tag_ids=[5, 6], tag_search_protocol=1, application_state_text="unknown",
    )
    store.observe_calibration(status, "2", lambda: 1)
    accepted = store.snapshot()
    assert accepted.calibration_config == _CONFIG and accepted.calibration_service_warning == "校准应用结果未知"
    status.configured_tag_ids = []
    store.observe_calibration(status, "2", lambda: 1)
    assert store.snapshot().calibration_config.tag_ids == frozenset()
    store.observe_calibration(status, "2", lambda: 2)
    rejected = store.snapshot()
    assert rejected.calibration_config is None and not rejected.calibration_service_warning
    assert rejected.calibration_service_error == "校准状态发布者不唯一或已离线"
    count = Mock(return_value=1)
    status.config_fingerprint = ""
    store.observe_calibration(status, "2", count)
    assert store.snapshot().calibration_service_warning == "校准服务配置不完整"
    store.observe_calibration(status, "other", count)
    assert store.snapshot().calibration_service_error == "校准服务接口版本不兼容"
    count.assert_not_called()


def test_calibration_config_expires_and_clears(monkeypatch):
    store = _VehicleStateStore("test")
    monkeypatch.setattr("ground_station_core.ros_controller.time.monotonic", lambda: 10.)
    store.update_calibration(_CONFIG, warning="应用未知")
    assert store.snapshot().calibration_config == _CONFIG
    monkeypatch.setattr("ground_station_core.ros_controller.time.monotonic", lambda: 13.)
    assert store.snapshot().calibration_config == _CONFIG
    assert not store.snapshot().calibration_service_error
    monkeypatch.setattr("ground_station_core.ros_controller.time.monotonic", lambda: 14.)
    stale = store.snapshot()
    assert stale.calibration_config is None and stale.calibration_service_error == "校准服务状态超时"
    assert stale.calibration_service_warning == "应用未知"
    store.update_calibration(None, error="不兼容")
    monkeypatch.setattr("ground_station_core.ros_controller.time.monotonic", lambda: 18.)
    assert store.snapshot().calibration_service_error == "不兼容"
    assert not store.snapshot().calibration_service_warning
    store.update_calibration(_CONFIG)
    store.mark_disconnected()
    empty = store.snapshot()
    assert empty.calibration_config is None
    assert not empty.calibration_service_error and not empty.calibration_service_warning


def test_no_warning_for_empty_valid_or_upstream_takeoff():
    window, ros = _window(_operational_snapshot(armed=False))
    try:
        window._environment_active = True
        window._connection_mode = "hardware"
        window._refresh()
        window._show_notice = Mock()
        window._confirm_action = Mock(return_value=False)
        window._takeoff()
        window.waypoints.replace_waypoints((_POINT, _CAL), "合法航线")
        window._takeoff()
        window.waypoints.replace_waypoints((_POINT._replace(z=0.),), "无关本地航线")
        window._takeoff(upstream=True)
        window._show_notice.assert_not_called()
        assert window._confirm_action.call_count == 3 and not ros.calls
    finally:
        _close_window(window)


def test_click_warns_once_then_respects_confirmation(tmp_path):
    snapshot = replace(_operational_snapshot(armed=False), on_ground=True, calibration_config=_CONFIG)
    window, ros = _window(snapshot, factory=_window_factory(tmp_path))
    try:
        window._environment_active = True
        window._connection_mode = "hardware"
        points = (_POINT._replace(z=0.), _CAL._replace(calibration_tag_id=7, z=51.))
        window.waypoints.replace_waypoints(points, "起飞前提示")
        window._refresh()
        events = []
        window._show_notice = lambda title, body, icon: events.append((body, icon))
        window._confirm_action = lambda *a, **kw: events.append("confirm") or False
        window.operations.takeoff_button.click()
        assert len(events) == 2 and events[1] == "confirm" and not ros.calls
        body, icon = events[0]
        assert icon == QMessageBox.Icon.Warning
        assert "#1" in body and "#2" in body and "Tag 7" in body and "3 个问题" in body
        window._confirm_action = lambda *a, **kw: True
        window.operations.takeoff_button.click()
        assert len(events) == 3 and window.waypoints.waypoints == points
        assert [name for name, _ in ros.calls] == ["takeoff"]
    finally:
        _close_window(window)


def test_long_warning_scrolls_and_does_not_block_simulation():
    window, ros = _window(_operational_snapshot(armed=False))
    try:
        window._environment_active = True
        window._connection_mode = "simulation"
        window.waypoints.replace_waypoints((_POINT._replace(z=0.),) * 256, "长航线")
        window._refresh()
        views = []

        def dismiss():
            dialog = QApplication.activeModalWidget()
            listing = dialog.findChild(QPlainTextEdit)
            views.append((listing.toPlainText(), listing.verticalScrollBar().maximum()))
            dialog.reject()

        QTimer.singleShot(50, dismiss)
        window.operations.takeoff_button.click()
        assert len(views) == 1 and "#256" in views[0][0] and views[0][1] > 0
        assert [name for name, _ in ros.calls] == ["takeoff"]
    finally:
        _close_window(window)


@pytest.mark.parametrize("late_config", [False, True])
def test_inspection_rejects_adapted_route_before_queue(late_config, tmp_path):
    """原始 02 不含校准点，03 必须检查适配副本及倒计时中新收到的机载配置。"""
    from ground_station_core.upstream.mapping import parse_command

    snapshot = replace(_operational_snapshot(armed=False), on_ground=True)
    missing_tags = replace(snapshot, calibration_config=_CONFIG)
    initial = snapshot if late_config else missing_tags
    window, ros = _window(initial, factory=_window_factory(tmp_path))

    def countdown(*args, **kwargs):
        ros.current_snapshot = missing_tags
        return True

    try:
        window._environment_active = True
        window._connection_mode = "hardware"
        window._show_notice = Mock()
        window._confirm_action = Mock(side_effect=countdown)
        stage = parse_command({
            "clientNo": "UAV01001", "commandNo": "02",
            "taskPoints": [{"index": 1, "x": 1, "y": 0, "z": 1, "forwardAngle": 0,
                            "cameraAngle": 0, "photoNo": 1}],
        }, "UAV01001")
        window._handle_upstream_command(stage)
        assert not any(point.is_calibration for point in window.waypoints.waypoints)
        execute = parse_command({"clientNo": "UAV01001", "commandNo": "03"}, "UAV01001")
        window._handle_upstream_command(execute)
        assert window._confirm_action.call_count == int(late_config)
        window._show_notice.assert_not_called()
        assert not ros.calls and window._upstream_sequence is None and not window._pending_commands
        messages = [e.message for e in window.event_log.snapshot()
                    if e.source == "upstream" and "03 巡检航点预检失败" in e.message]
        assert len(messages) == 1 and "航点 #2" in messages[0] and "Tag 8" in messages[0]
        assert "Tag 7" in messages[0] and "Tag 1" in messages[0]
        # 配置未知不作失败推断，也不残留上次拒绝的组合锁。
        ros.current_snapshot = snapshot
        window._confirm_action = Mock(return_value=True)
        window._handle_upstream_command(execute)
        assert not ros.calls
        assert [args[1] for name, args in window._upstream.calls if name == "failure"] == ["航点检查未通过"]
        window._handle_upstream_command(stage)
        window._handle_upstream_command(execute)
        assert [name for name, _ in ros.calls] == ["takeoff"]
    finally:
        _close_window(window)


def test_inspection_blocks_invalid_altitude_but_standalone_takeoff_ignores_route():
    from ground_station_core.upstream.mapping import parse_command

    window, ros = _window(_operational_snapshot(armed=False))
    try:
        _connect_simulation(window)
        window.waypoints.replace_waypoints((_POINT._replace(z=0.), _POINT._replace(z=51.)), "高度")
        window._show_notice = Mock()
        for number in ("03", "01"):
            window._handle_upstream_command(parse_command(
                {"clientNo": "UAV01001", "type": 1, "commandNo": number}, "UAV01001",
            ))
            if number == "03":
                assert not ros.calls and window._upstream_sequence is None
                assert any("航点 #1" in e.message and "航点 #2" in e.message
                           for e in window.event_log.snapshot() if e.source == "upstream")
        window._show_notice.assert_not_called()
        assert [name for name, _ in ros.calls] == ["takeoff"]
    finally:
        _close_window(window)
