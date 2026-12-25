"""Verify map task coordinates and ground-only switching without a vehicle."""

import math
from dataclasses import replace
from types import SimpleNamespace

import pytest

from ground_station_core.models import CommandResult, VehicleSnapshot
from ground_station_core.ros_controller import GroundStationRosController, task_waypoint_to_local
from ground_station_core.waypoint_io import Waypoint
from tests.support.qt import _close_window, _operational_snapshot, _window


def test_map_preview_applies_translation_rotation_and_heading() -> None:
    """Odin map numbers must be transformed before using the MAVROS map label."""
    snapshot = VehicleSnapshot(
        navigation_frame="map", task_to_local=(4, -2, 3, 0, 0, math.sqrt(0.5), math.sqrt(0.5)),
    )
    assert task_waypoint_to_local((2, 0, -1, 0), snapshot) == pytest.approx((4, 0, 2, math.pi / 2))
    assert task_waypoint_to_local((2, 0, -1, 0), VehicleSnapshot()) == (2, 0, -1, 0)
    with pytest.raises(ValueError, match="定位"):
        task_waypoint_to_local((2, 0, -1, 0), replace(snapshot, navigation_ready=False))


def test_navigation_switch_preserves_waypoints_and_follows_real_status() -> None:
    """Two successive mode changes wait for actual frame and lease recovery."""
    window, ros = _window(replace(_operational_snapshot(armed=False), on_ground=True))
    ros.request_navigation_mode = lambda mode: ros._record("navigation_mode", mode)
    window._confirm_action = lambda *args, **kwargs: True
    try:
        window._environment_active = True
        window._connection_mode = "hardware"
        points = (Waypoint(1.0, 0.0, 1.0, 0.0),)
        window.waypoints.replace_waypoints(points, "test")
        window._refresh()
        assert window.navigation_switch.isEnabled()
        for expected_frame in ("map", "odom"):
            window.navigation_switch.click()
            assert ros.calls[-1] == ("navigation_mode", expected_frame)
            assert not window.navigation_switch.isEnabled()
            ros.current_snapshot = replace(ros.current_snapshot, navigation_frame=expected_frame)
            window._navigation_switch_started -= 2
            window._refresh()
            window._refresh()
            assert window._navigation_switch_target is None
            assert window.navigation_switch.isChecked() == (expected_frame == "map")
            assert window.correction_panel_button.isEnabled() == (expected_frame == "odom")
            assert window.waypoints.waypoints == points
        ros.current_snapshot = replace(ros.current_snapshot, navigation_frame="map", navigation_ready=False,
                                       navigation_detail="等待重定位")
        window._refresh()
        assert not window.operations.takeoff_button.isEnabled()
        assert window.operations.altitude_summary_value.text() == "--"
        assert "等待重定位" in window.activity_banner.message_label.text()
    finally:
        _close_window(window)


def test_map_pose_capture_and_return_keep_their_respective_frames() -> None:
    """Captured points use map pose; an explicit home command still uses FCU local."""
    snapshot = replace(_operational_snapshot(armed=True), navigation_frame="map",
                       task_position=(10.0, -4.0, -2.0), task_yaw=1.2)
    window, ros = _window(snapshot)
    try:
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()
        window.waypoints._add_current_waypoint()
        assert window.waypoints.waypoints == (Waypoint(10.0, -4.0, -2.0, 1.2),)
        calls = []
        ros.request_waypoints = lambda *args, **kwargs: calls.append((args, kwargs)) or 77
        assert window._start_return_sequence("return", snapshot)
        assert calls[-1][0][0][0][:3] == (0.0, 0.0, window.operations.takeoff_altitude())
        assert calls[-1][1] == {"local_coordinates": True}
        assert window.waypoints.waypoints == (Waypoint(10.0, -4.0, -2.0, 1.2),)
    finally:
        _close_window(window)


def test_navigation_restart_acceptance_has_a_service_result() -> None:
    """Restart acceptance completes locally even if the service then exits."""
    controller = GroundStationRosController(source_id="test")
    ticket = controller.request_navigation_mode("map")
    command = controller._command_queue.get_nowait()
    future = SimpleNamespace(done=lambda: True, result=lambda: SimpleNamespace(accepted=True, message="重启中"))
    pending = {ticket: (future, command, 100.0)}
    controller._poll_pending_services(pending)
    result = controller.results_after(0)[-1]
    assert result.success and result.final and result.command == "navigation_mode"
    assert not pending


@pytest.mark.parametrize("legacy,frame", [(False, "odom"), (True, "map")])
def test_restart_onboard_waits_for_reconnection(monkeypatch, legacy, frame):
    """Restart in place, never hot-reboot the FCU or accept old status as recovery."""
    if legacy:
        from ground_station_core.qt_ui.legacy.main_window import GroundStationWindow
        monkeypatch.setattr("tests.support.qt.GroundStationWindow", GroundStationWindow)
    idle = replace(_operational_snapshot(armed=False), on_ground=True, navigation_frame=frame)
    window, ros = _window(idle)
    ros.request_navigation_mode = lambda mode: ros._record("navigation_mode", mode)
    try:
        button = window.restart_onboard_button
        assert button.isVisible() and not button.isEnabled()
        window._environment_active = True
        window._connection_mode = "hardware"
        for change in (dict(armed=True), dict(on_ground=False), dict(calibration_active=True),
                       dict(waypoint_count=1), dict(control_authority=False), dict(local_position_valid=False)):
            ros.current_snapshot = replace(idle, **change)
            window._refresh()
            assert not button.isEnabled()
        ros.current_snapshot = idle
        window._refresh()
        assert button.isEnabled()
        window._confirm_action = lambda *args, **kwargs: False
        button.click()

        def change_state(*args, **kwargs):
            ros.current_snapshot = replace(idle, armed=True)
            return True

        window._confirm_action = change_state
        button.click()
        assert not ros.calls
        ros.current_snapshot = idle
        window._refresh()
        window._confirm_action = lambda *args, **kwargs: True
        button.click()
        assert ros.calls == [("navigation_mode", frame)]
        ros.results.append(CommandResult(1, 1, "navigation_mode", True, "重启中"))
        window._navigation_switch_started -= 3
        window._refresh()
        window._refresh()
        assert window._navigation_switch_target == frame
        assert not button.isEnabled() and not window.reboot_fcu_button.isEnabled()
        ros.current_snapshot = (replace(idle, lease_active=False, control_authority=False) if legacy
                                else replace(idle, onboard_available=False, connected=False))
        window._refresh()
        ros.current_snapshot = replace(idle, control_authority=False)
        window._refresh()
        assert window._navigation_switch_target == frame
        ros.current_snapshot = replace(idle, navigation_ready=False)
        window._refresh()
        assert window._navigation_switch_target == frame
        ros.current_snapshot = idle
        window._refresh()
        window._refresh()
        assert window._navigation_switch_target is None
        assert button.isEnabled()
        button.click()
        window._navigation_switch_started -= 3
        ros.current_snapshot = replace(idle, status_message="定位切换失败：Tag active")
        window._refresh()
        assert window._navigation_switch_target is None
        assert "Tag active" in window.activity_banner.message_label.text()
    finally:
        _close_window(window)
