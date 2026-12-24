"""手动起飞的航点警告只读、一次汇总，保留原有确认与准入。"""

from dataclasses import replace
from functools import partial
from unittest.mock import Mock, patch

import pytest
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QApplication, QMessageBox, QPlainTextEdit

from ground_station_core.models import (
    CalibrationConfig, WaypointFlightStrategy as Strategy, WaypointReferenceGenerator as Generator,
    WaypointTrackingController as Controller,
)
from ground_station_core.qt_ui.waypoint_preflight import waypoint_errors
from ground_station_core.ros_controller import _VehicleStateStore
from ground_station_core.waypoint_io import Waypoint
from tests.support.qt import _close_window, _operational_snapshot, _window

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


def test_calibration_config_expires_and_clears(monkeypatch):
    store = _VehicleStateStore("test")
    monkeypatch.setattr("ground_station_core.ros_controller.time.monotonic", lambda: 10.)
    store.update_calibration(_CONFIG)
    assert store.snapshot().calibration_config == _CONFIG
    monkeypatch.setattr("ground_station_core.ros_controller.time.monotonic", lambda: 14.)
    assert store.snapshot().calibration_config is None
    store.update_calibration(_CONFIG)
    store.mark_disconnected()
    assert store.snapshot().calibration_config is None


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


@pytest.mark.parametrize("legacy", [False, True])
def test_click_warns_once_then_respects_confirmation(legacy, tmp_path):
    from ground_station_core.qt_ui.legacy.main_window import GroundStationWindow as LegacyWindow

    snapshot = replace(_operational_snapshot(armed=False), on_ground=True, calibration_config=_CONFIG)
    if legacy:
        factory = partial(LegacyWindow, startup_preferences_path=tmp_path / "startup.json")
        with patch("tests.support.qt.GroundStationWindow", factory):
            window, ros = _window(snapshot)
    else:
        window, ros = _window(snapshot)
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
