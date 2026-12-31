"""Verify map task coordinates and ground-only switching without a vehicle."""

import math
from dataclasses import replace
from types import SimpleNamespace

import pytest

from ground_station_core.command_results import poll_services
from ground_station_core.models import CommandResult, VehicleSnapshot
from ground_station_core.ros_controller import GroundStationRosController, task_waypoint_to_local
from ground_station_core.waypoint_io import Waypoint
from tests.support.qt import _close_window, _operational_snapshot, _window, _window_factory


def test_map_preview_applies_translation_rotation_and_heading() -> None:
    """Odin map numbers must be transformed before using the MAVROS map label."""
    snapshot = VehicleSnapshot(
        navigation_frame="map", task_to_local=(4, -2, 3, 0, 0, math.sqrt(0.5), math.sqrt(0.5)),
    )
    assert task_waypoint_to_local((2, 0, -1, 0), snapshot) == pytest.approx((4, 0, 2, math.pi / 2))
    assert task_waypoint_to_local((2, 0, -1, 0), VehicleSnapshot()) == (2, 0, -1, 0)
    with pytest.raises(ValueError, match="定位"):
        task_waypoint_to_local((2, 0, -1, 0), replace(snapshot, navigation_ready=False))


@pytest.fixture
def restart_clock(monkeypatch):
    """Advance only navigation restart time, without affecting Qt or other workflows."""
    clock = SimpleNamespace(now=20.0)
    monkeypatch.setattr("ground_station_core.navigation_restart.time",
                        SimpleNamespace(monotonic=lambda: clock.now))
    return clock


def test_navigation_switch_preserves_waypoints_and_follows_real_status(restart_clock) -> None:
    """Two successive mode changes wait for actual frame and lease recovery."""
    window, ros = _window(replace(_operational_snapshot(armed=False), on_ground=True))
    ros.request_navigation_mode = lambda mode, **options: ros._record("navigation_mode", mode)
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
            restart_clock.now += 2
            window._refresh()
            window._refresh()
            assert window._navigation_restart.target is None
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
                       task_position=(10.0, -4.0, -2.0), task_yaw=1.2,
                       waypoint_configuration_locked=True, locked_reference_generator=2,
                       locked_tracking_controller=1, locked_motion_guard=2)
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
        assert calls[-1][1] == {
            "local_coordinates": True, "motion_guard": 2, "confirmed_navigation": ("map", ""),
            "confirmed_generation": 1, "confirmed_lease_generation": 41,
        }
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
    poll_services(pending, controller._command_results.record)
    result = controller.results_after(0)[-1]
    assert result.success and result.final and result.command == "navigation_mode"
    assert not pending


@pytest.mark.parametrize("frame", ["odom", "map"])
@pytest.mark.parametrize("interruption", [
    pytest.param(dict(onboard_available=False, connected=False), id="offline"),
    pytest.param(dict(lease_active=False, control_authority=False), id="lease-lost"),
])
def test_restart_onboard_waits_for_reconnection(tmp_path, frame, interruption, restart_clock):
    """Restart in place, never hot-reboot the FCU or accept old status as recovery."""
    idle = replace(_operational_snapshot(armed=False), on_ground=True, navigation_frame=frame)
    window, ros = _window(idle, factory=_window_factory(tmp_path))
    ros.request_navigation_mode = lambda mode, **options: ros._record("navigation_mode", mode)
    try:
        button = window.restart_onboard_button
        window.preflight.button.click()
        assert button.isVisible() and not button.isEnabled()
        window._environment_active = True
        window._connection_mode = "hardware"
        for change in (dict(armed=True), dict(on_ground=False), dict(calibration_active=True),
                       dict(waypoint_count=1), dict(control_authority=False), dict(origin_pending=True)):
            ros.current_snapshot = replace(idle, **change)
            window._refresh()
            assert not button.isEnabled()
        ros.current_snapshot = replace(idle, local_position_valid=False)
        window._refresh()
        assert button.isEnabled() and not window.navigation_switch.isEnabled()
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
        restart_clock.now += 3
        window._refresh()
        window._refresh()
        assert window._navigation_restart.target == frame
        assert not button.isEnabled() and not window.reboot_fcu_button.isEnabled()
        ros.current_snapshot = replace(idle, **interruption)
        window._refresh()
        ros.current_snapshot = replace(idle, control_authority=False)
        window._refresh()
        assert window._navigation_restart.target == frame
        ros.current_snapshot = replace(idle, navigation_ready=False)
        window._refresh()
        assert window._navigation_restart.target == frame
        ros.current_snapshot = idle
        window._refresh()
        window._refresh()
        assert window._navigation_restart.target is None
        assert button.isEnabled()
        button.click()
        restart_clock.now += 3
        ros.current_snapshot = replace(idle, status_message="定位切换失败：Tag active")
        window._refresh()
        assert window._navigation_restart.target is None
        assert "Tag active" in window.activity_banner.message_label.text()
    finally:
        _close_window(window)


@pytest.mark.parametrize("elapsed, failed, recovered, expected", [
    (1.0, True, True, None),
    (1.001, True, True, "定位切换失败：old"),
    (1.001, False, True, "已恢复 map 机载连接与控制权；航点数值保持不变"),
    (120.0, False, False, None),
    (120.001, False, False, "未能确认机载重连，请检查机载服务和控制权"),
    (120.001, False, True, "已恢复 map 机载连接与控制权；航点数值保持不变"),
])
def test_navigation_restart_boundaries(restart_clock, elapsed, failed, recovered, expected):
    """Match the old strict comparisons and failure, recovery, timeout ordering."""
    idle = replace(_operational_snapshot(armed=False), on_ground=True)
    window, ros = _window(idle)
    ros.request_navigation_mode = lambda mode, **options: ros._record("navigation_mode", mode)
    window._confirm_action = lambda *args, **kwargs: True
    try:
        window._environment_active = True
        window._connection_mode = "hardware"
        window._refresh()
        window.navigation_switch.click()
        assert ros.calls == [("navigation_mode", "map")]
        restart_clock.now += elapsed
        snapshot = replace(idle, navigation_frame="map" if recovered else "odom",
                           status_message="定位切换失败：old" if failed else "")
        window._refresh_navigation_restart(snapshot)
        pending = expected is None
        assert ("navigation_mode" in window._pending_commands) is pending
        assert window._navigation_restart.target == ("map" if pending else None)
        if not pending:
            assert window.activity_banner.message_label.text() == expected
    finally:
        _close_window(window)


@pytest.mark.parametrize("operation", ["flight-controller", "onboard", "switch"])
@pytest.mark.parametrize("handover", ["unchanged", "confirmation", "before-call"])
def test_maintenance_confirmation_cannot_borrow_a_later_grant(tmp_path, operation, handover):
    """Keep the same name and connection. Change only the grant before or after UI revalidation."""
    from builtin_interfaces.msg import Time
    from guided_interfaces.srv import FlightCommand, SetNavigationMode

    from ground_station_core.command_transport import CommandEndpoints, ServiceEndpoint

    idle = replace(_operational_snapshot(armed=False), on_ground=True, lease_generation=41)
    window, ros = _window(idle, factory=_window_factory(tmp_path))
    try:
        window._timer.stop()
        window._environment_active, window._connection_mode = True, "hardware"
        client = GroundStationRosController(source_id=ros.source_id)
        client.enable_control()
        ros.current_snapshot = client._state._snapshot = replace(
            idle, lease_client_instance=client.client_instance, lease_grant_sequence=client._lease.next_sequence(),
        )
        ros.connection_generation, ros.lease_generation = client.connection_generation, 41
        ros.results_after, ros.wait_for_result = client.results_after, client.wait_for_result
        method = "request_reboot_fcu" if operation == "flight-controller" else "request_navigation_mode"
        confirmations, tickets, sent = [], [], []

        def reacquire():
            ros.current_snapshot = client._state._snapshot = replace(
                idle, lease_generation=42, lease_client_instance=client.client_instance,
                lease_grant_sequence=client._lease.next_sequence(),
            )
            ros.lease_generation = 42

        def confirm(*args, **kwargs):
            confirmations.append(args[0])
            if handover == "confirmation":
                reacquire()
            return True

        def submit(*args, **kwargs):
            if handover == "before-call":
                reacquire()
            tickets.append(getattr(client, method)(*args, **kwargs))
            return tickets[-1]

        window._confirm_action = confirm
        setattr(ros, method, submit)
        window._refresh()
        if operation == "flight-controller":
            window._reboot_fcu()
        else:
            window.navigation_switch.setChecked(operation == "switch")
            window._request_navigation_restart(same_mode=operation == "onboard")

        assert len(confirmations) == 1
        service = SimpleNamespace(service_is_ready=lambda: True, call_async=sent.append)
        clock = SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time))
        client._command_transport(CommandEndpoints(
            node=SimpleNamespace(get_clock=lambda: clock), flight=ServiceEndpoint(service, FlightCommand.Request),
            navigation=ServiceEndpoint(service, SetNavigationMode.Request),
        )).send_one()
        assert [r.lease_generation for r in sent] == ([41] if handover == "unchanged" else [])
        if handover != "unchanged":
            assert not tickets and not window._pending_commands and window._navigation_restart.target is None
            assert client._command_queue.empty()
            if handover == "before-call":
                assert "持权" in window.activity_banner.message_label.text()
        elif operation == "flight-controller":
            assert sent[0].command == FlightCommand.Request.COMMAND_REBOOT_FCU
        else:
            assert sent[0].mode == ("map" if operation == "switch" else "odom")
    finally:
        _close_window(window)
