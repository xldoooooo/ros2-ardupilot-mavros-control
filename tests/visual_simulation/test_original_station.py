"""原窗口切换用离线客户端替身，覆盖身份、草稿、工具页和自动连接。"""

import json
import signal
import sys
from dataclasses import replace
from unittest.mock import Mock

import pytest
from PySide6.QtCore import QSignalBlocker
from PySide6.QtWidgets import QMenu, QWidget

from ground_station_core.models import (
    CommandResult,
    MotionGuardMode,
    WaypointReferenceGenerator,
)
from ground_station_core.process_manager import CleanupReport
from ground_station_core.waypoint_io import RouteTag, Waypoint
from tests.support.qt import (
    _application,
    _close_window,
    _operational_snapshot,
    _wait_for,
    _window,
    _window_factory,
)
from visual_simulation import station_settings
from visual_simulation.session import Session


@pytest.mark.parametrize("qt_code, errors, expected", [
    (0, (), 0), (0, ("归档失败",), 1), (7, ("归档失败",), 7),
])
def test_station_cli_forwards_termination_to_the_window(tmp_path, monkeypatch, capsys, qt_code, errors, expected):
    """命令行关闭走原窗口主动 STOP，命令行返回前完成后端收尾并恢复信号。"""
    from visual_simulation import station as cli

    app = _application()
    window = Mock()
    window.finalize_process_exit.return_value = CleanupReport(errors=errors)
    previous = signal.getsignal(signal.SIGTERM)

    def execute():
        handler = signal.getsignal(signal.SIGTERM)
        assert handler is not previous and callable(handler)
        handler(signal.SIGTERM, None)
        window.request_external_shutdown.assert_not_called()
        _wait_for(lambda: window.request_external_shutdown.called)
        window.request_external_shutdown.assert_called_once_with("SIGTERM")
        window.finalize_process_exit.assert_not_called()
        return qt_code

    monkeypatch.setattr(app, "exec", execute)
    monkeypatch.setattr(cli, "resources", lambda *_args, **_options: [])
    monkeypatch.setattr(cli, "create_window", lambda *_: window)
    monkeypatch.setattr(cli, "apply_theme", lambda _: None)
    assert cli.run(tmp_path, "fuyang", "timed", 42, False) == expected
    assert ("归档失败" in capsys.readouterr().err) == bool(errors)
    window.finalize_process_exit.assert_called_once_with()
    assert signal.getsignal(signal.SIGTERM) is previous


def test_shutdown_during_connection_confirmation_cannot_reopen_hardware(tmp_path, monkeypatch):
    window, _ = _window(_operational_snapshot(armed=False), factory=_window_factory(tmp_path))
    connect = Mock()
    monkeypatch.setattr(window._environment, "initialize_hardware", connect)

    def confirm(*_args, **_options):
        window._shutting_down = True  # The signal timer ran in the modal event loop.
        return True

    monkeypatch.setattr(window, "_confirm_action", confirm)
    try:
        window._initialize_hardware()
        assert window._shutting_down
        connect.assert_not_called()
    finally:
        _close_window(window)


@pytest.fixture
def station(tmp_path, monkeypatch):
    window, old = _window(_operational_snapshot(armed=False), factory=_window_factory(tmp_path))
    window._timer.stop()
    window._auto_connect_timer.stop()
    window._connection_mode = "hardware"
    window._environment_active = True
    window._upstream.set_session_mode = Mock()
    monkeypatch.setattr(window, "_confirm_action", lambda *_args, **_options: True)
    try:
        yield window, old
    finally:
        _close_window(window)


def _session(tmp_path, monkeypatch, launch, experiment="timed"):
    """仅使用真实客户端的配置、编辑器及本地状态，绝不启动仿真进程。"""
    session = Session(tmp_path, experiment=experiment)
    monkeypatch.setattr(session, "initialize_simulation", launch)
    monkeypatch.setattr(session, "cleanup", lambda: CleanupReport())
    select = Mock(return_value=(session, {"scene": "fuyang", "calibration": experiment, "business": False,
                                         "media_source": "sample", "seed": 42}))
    monkeypatch.setattr(station_settings, "select_session", select)
    return session, select


@pytest.mark.parametrize("change", [
    {"armed": True}, {"on_ground": False}, {"onboard_available": False},
    {"connected": False}, {"endpoint_conflict": True}, {"origin_pending": True},
])
def test_unknown_or_flying_aircraft_keeps_its_control_and_disconnect(station, monkeypatch, change):
    w, old = station
    old.current_snapshot = replace(old.snapshot(), **change)
    w._refresh()
    dialog = Mock(side_effect=AssertionError("禁止切换"))
    monkeypatch.setattr(station_settings, "select_session", dialog)
    w._simulation.choose()
    dialog.assert_not_called()
    assert w._ros is old and w._environment.cleanup_calls == 0
    assert w.operations.disconnect_hardware_button.isEnabled()
    w._upstream.set_session_mode.assert_not_called()


def test_pole_edits_wait_for_fresh_manual_scan_or_rejection(station, tmp_path, monkeypatch):
    """待机时本来就无柱，旧扫描不能证明撤除指令已生效。"""
    from visual_simulation.station import ResearchTools

    w, _ = station
    session = Session(tmp_path, "cylinder", {"native_planner": True, "strategy": "avoid"})
    tools = ResearchTools(w, session)
    request = Mock(side_effect=[7, 8])
    monkeypatch.setattr(session, "request_obstacle", request)
    monkeypatch.setattr(session, "observe", Mock())
    monkeypatch.setattr(tools, "_active", lambda: True)
    scan = {"t": 1., "count": 3, "automatic": True, "cylinder": None, "revision": 0}
    frames = Mock(return_value=(scan, 1.))
    monkeypatch.setattr(session, "scan_frame", frames)
    receipt = Mock(return_value=None)
    monkeypatch.setattr(session, "wait_for_result", receipt)
    tools.attach(QMenu(w))
    try:
        insert, remove = [a for a in tools.menu.actions() if a.text().startswith(("插入圆柱", "撤除圆柱"))]
        remove.trigger()
        assert not insert.isEnabled() and not remove.isEnabled()
        tools._obstacle(True)
        request.assert_called_once_with(False)
        receipt.return_value = CommandResult(1, 7, "obstacle", True, "已排队")
        tools.refresh()
        assert not insert.isEnabled()
        scan.update(revision=1, cylinder=True)
        tools.refresh()
        assert not insert.isEnabled()
        scan.update(automatic=False, revision=2, cylinder=None)
        tools.refresh()
        assert insert.isEnabled() and "手动 · 无柱" in tools.pole_status.text()
        insert.trigger()
        receipt.return_value = CommandResult(2, 8, "obstacle", False, "已失权")
        tools.refresh()
        assert remove.isEnabled()
        frames.return_value = scan, 2.
        tools.refresh()
        assert not insert.isEnabled() and not remove.isEnabled()
    finally:
        tools.detach()


def test_connected_station_must_match_confirmation_and_hides_credentials(station, tmp_path, monkeypatch):
    """上位机可以在弹窗中重连，站点变化和主动取消都保留原飞行连接。"""
    w, old = station
    backend, launch = w._environment, Mock()
    _, select = _session(tmp_path, monkeypatch, launch)
    select.return_value[1]["business"] = True
    current = replace(w._upstream.snapshot(), url="wss://user:secret@host.invalid:8531/path?token=private",
                      client_no="FIRST", connected=True)
    snapshot = Mock(return_value=current)
    monkeypatch.setattr(w._upstream, "snapshot", snapshot)

    def change(_title, body):
        assert "wss://host.invalid:8531" in body and "FIRST" in body
        assert "secret" not in body and "private" not in body
        snapshot.return_value = replace(current, client_no="SECOND")
        return True

    monkeypatch.setattr(w, "_confirm_action", change)
    w._simulation.choose()
    assert "上位机连接已变化" in w.activity_banner.message_label.text()
    monkeypatch.setattr(w, "_confirm_action", lambda *_args: False)
    w._simulation.choose()
    assert w._ros is old and not backend.cleanup_calls and not launch.called
    w._upstream.set_session_mode.assert_not_called()


def test_default_button_handles_missing_optional_simulation(tmp_path, monkeypatch):
    """普通桌面缺少仿真模块时仍可使用实机入口，禁止启动其他仿真后端。"""
    w, old = _window(_operational_snapshot(armed=False), factory=_window_factory(tmp_path))
    try:
        backend = w._environment
        assert not w._simulation.only and not w._simulation.launch.isVisible()
        assert w.operations.simulation_button.isEnabled()
        monkeypatch.setitem(sys.modules, "visual_simulation.station_settings", None)
        w.operations.simulation_button.click()
        assert "无法启动隔离仿真" in w.activity_banner.message_label.text()
        assert w._ros is old and w._environment is backend and not backend.cleanup_calls
        assert w.operations.hardware_button.isEnabled() and not w._simulation.active
    finally:
        _close_window(w)


def test_failed_setup_import_and_state_change_during_selection_preserve_old_binding(station, tmp_path, monkeypatch):
    w, old = station
    backend = w._environment
    with monkeypatch.context() as patch:
        patch.setitem(sys.modules, "visual_simulation.station_settings", None)
        w._simulation.choose()
        assert "无法启动隔离仿真" in w.activity_banner.message_label.text()
    launch = Mock()
    session, select = _session(tmp_path, monkeypatch, launch)
    select.side_effect = ValueError("容量不足")
    w._simulation.choose()
    assert "容量不足" in w.activity_banner.message_label.text()

    def changed(*_args, **_kwargs):
        old.current_snapshot = replace(old.snapshot(), armed=True)
        return session, select.return_value[1]

    select.side_effect = changed
    w._simulation.choose()
    assert w._ros is old and w._environment is backend and not backend.cleanup_calls
    assert not launch.called and not w._simulation.active
    w._upstream.set_session_mode.assert_not_called()


@pytest.mark.parametrize(("mode", "summary"), [("timed", "定时 5 秒"), ("multi", "视觉多码")])
def test_simulation_header_fits_before_and_after_resizing(station, tmp_path, monkeypatch, mode, summary):
    """最小宽度启动时自检不被页签遮住，恢复大窗能看到完整的校准信息。"""
    w, _ = station
    w.resize(820, 550)
    launch = Mock(return_value=True)
    session, select = _session(tmp_path, monkeypatch, launch, mode)
    select.return_value[1]["business"] = True
    w._simulation.choose()
    _wait_for(lambda: w._ros is session)
    launch.call_args.args[1](True, "模拟就绪")
    for width in (820, 1170, 1490, 820):
        w.resize(width, 550)
        _application().processEvents()
        assert w.nav_left.geometry().right() < w.window_controls.x()
        assert "上位机" in w._simulation.badge.text()
        assert summary in w._simulation.info.toolTip()
        if width == 1490:
            assert summary in w._simulation.badge.text()


def test_original_station_switch_and_reopen_are_scoped_to_client(station, tmp_path, monkeypatch):
    w, old = station
    backend = w._environment
    w._workflow.source.capture_cursor = 126
    old.results.append(CommandResult(55, 1, "hover", True, "旧结果"))
    with QSignalBlocker(w.auto_connect_checkbox):
        w.auto_connect_checkbox.setChecked(True)
    w._save_startup_preferences()
    saved = (tmp_path / "startup.json").read_bytes()
    w.operations.takeoff_altitude_input.setValue(2.3)
    hardware, simulated = Waypoint(1., 2., 2.3, 0., False, True, 0), Waypoint(0., 0., 1.2, 0., True, True, 2)
    w.waypoints.replace_waypoints((hardware,), "原航线", tags={0: RouteTag(1, 2, 0, 0, .2)})
    original, origin = w.waypoints.route, w.operations.origin()
    monkeypatch.setattr(w, "_create_tool", lambda key: QWidget())
    w._detached_actions["camera"].setChecked(True)
    w._show_page("camera")
    assert w._page_views["camera"].isWindow()
    old_done = w._post(w._on_environment_done)
    for n in range(2):
        launch = Mock(return_value=True)
        session, select = _session(tmp_path, monkeypatch, launch)
        w._refresh()
        button = w.operations.simulation_button
        assert button.actions() == [w._simulation.replay, w._simulation.open_record]
        if n == 0:
            assert not button.isEnabled() and w._simulation.launch.isVisible()
            w._simulation.launch.trigger()
        else:
            assert button.isEnabled() and not w._simulation.launch.isVisible()
            button.click()
        _wait_for(lambda current=session: w._ros is current)
        assert w.isVisible() and not w.workspace.isWindow()
        assert not w._tool_pages and "camera" not in w._page_views
        assert w._simulation.active and w._environment is session and w._workflow_busy
        assert w._last_result_sequence == 0 and w._workflow.source.capture_cursor == 0
        assert w.preview.pose_source.__self__ is session and w.operations.origin() != origin
        assert not w.auto_connect_checkbox.isEnabled() and w.operations.stop_simulation_button.isEnabled()
        for key in ("camera", "files", "correction", "upstream"):
            w._show_page(key)
            assert not w._page_buttons[key].isEnabled() and key not in w._tool_pages
        w._test_hardware_communication()
        w._initialize_hardware()
        w._auto_connect_hardware()
        w._simulation.choose()
        select.assert_called_once()
        launch.assert_called_once()
        old_done(True, "晚到的首次连接结果")
        assert w._workflow_busy and not w._environment_active
        done = launch.call_args.args[1]
        if n == 0:
            done(True, "模拟就绪")
            assert w._connection_mode == "simulation"
            assert w.waypoints.waypoints != (hardware,)
            w.waypoints.replace_waypoints((simulated,), "仿真", tags={2: RouteTag(0, 0, 0, 0, .15)})
            w.operations.takeoff_altitude_input.setValue(1.2)
            session.results_after = lambda cursor: [CommandResult(1, 1, "hover", True, "新结果")] if not cursor else []
            w._consume_results()
            assert w._last_result_sequence == 1
        else:
            assert w.waypoints.waypoints == (simulated,) and w.operations.takeoff_altitude() == 1.2
            assert set(w.waypoints.route.tags) == {2}
        w._stop_simulation()
        _wait_for(lambda: w._ros is old)
        old_done = done
        old_done(True, "已取消会话迟到")
        w._auto_connect_hardware()
        assert w._connection_mode == "none" and backend.mode == "none"
        assert w._last_result_sequence == 55 and w._workflow.source.capture_cursor == 126
        assert w.waypoints.route == original and w.operations.origin() == origin
        assert w.operations.takeoff_altitude() == 2.3 and w.auto_connect_checkbox.isChecked()
        assert (tmp_path / "startup.json").read_bytes() == saved
        assert w._simulation.auto_paused and not old.calls and not backend.communication_tests
    data = json.loads((tmp_path / "isolated-simulation.json").read_text())
    assert data["drafts"]["fuyang"]["points"] == [list(simulated)]
    assert not any(name == "stop" for name, _ in w._upstream.calls)


def test_timed_session_keeps_the_visual_draft_and_original_strategy(station, tmp_path, monkeypatch):
    """同一场地从视觉巡线改成无图时，只改变本次可选策略。"""
    w, old = station
    errors = []
    monkeypatch.setattr(sys, "excepthook", lambda _, error, tb: errors.append(error))
    w.waypoints.strategy_combo.setCurrentIndex(3)
    w.waypoints.mode_combo.setCurrentIndex(1)
    assert w.waypoints.selected_strategy() == 3
    assert w.waypoints.selected_reference_generator() == WaypointReferenceGenerator.PATH_FOLLOW
    launch = Mock(return_value=True)
    session, _ = _session(tmp_path, monkeypatch, launch)
    draft = {
        "points": [[.42, 0., 1.1, 0., True, True, 2, False]],
        "tags": {"2": [0, 0, 0, 0, .15]}, "altitude": 1.1, "strategy": 3,
        "generator": 2, "tracker": 1, "controls": [0, 0, 0],
    }
    w._simulation.preferences.write_text(json.dumps({"options": {}, "drafts": {"fuyang": draft}}))
    w._simulation.choose()
    _wait_for(lambda: w._ros is session)
    launch.call_args.args[1](True, "模拟就绪")
    assert w.waypoints.selected_strategy() == 0 and w.operations.takeoff_altitude() == 1.1
    assert w.waypoints.selected_reference_generator() == WaypointReferenceGenerator.TRAPEZOIDAL_PROFILE
    assert w.waypoints.waypoints[0].x == .42 and set(w.waypoints.route.tags) == {2}
    w._stop_simulation()
    _wait_for(lambda: w._ros is old)
    assert not errors
    assert w.waypoints.selected_strategy() == 3
    assert w.waypoints.selected_reference_generator() == WaypointReferenceGenerator.PATH_FOLLOW
    assert json.loads(w._simulation.preferences.read_text())["drafts"]["fuyang"] == dict(
        draft, path_follow=False, motion_guard=0)


def test_session_mode_is_saved_separately_from_trajectory_settings(station, tmp_path, monkeypatch):
    """协议值 5 来自跟踪模式，重新选择场地不能沿用原连接的模式。"""
    w, old = station
    for attempt in range(2):
        launch = Mock(return_value=True)
        session, _ = _session(tmp_path, monkeypatch, launch)
        if not attempt:
            session.options["generator"] = "path_follow"
            session.options["motion_guard"] = "enforce"
        w._simulation.choose()
        _wait_for(lambda current=session: w._ros is current)
        launch.call_args.args[1](True, "模拟就绪")
        assert w.waypoints.selected_reference_generator() == WaypointReferenceGenerator.PATH_FOLLOW
        assert w.waypoints.selected_motion_guard() == MotionGuardMode.ENFORCE
        w._stop_simulation()
        _wait_for(lambda: w._ros is old)
        assert w.waypoints.selected_reference_generator() != WaypointReferenceGenerator.PATH_FOLLOW
        assert w.waypoints.selected_motion_guard() == MotionGuardMode.MONITOR


def test_setup_failure_after_cleanup_stays_idle(station, tmp_path, monkeypatch):
    w, old = station
    backend = w._environment
    launch = Mock(return_value=False)
    _session(tmp_path, monkeypatch, launch)
    w._simulation.choose()
    _wait_for(lambda: launch.called)
    assert w._ros is old and not w._environment_active and not w._workflow_busy
    assert backend.cleanup_calls == 1 and backend.mode == "none"
    assert w.isVisible() and not old.calls and not w._simulation.active


def test_failed_cleanup_restores_controls_and_retries_before_switch(station, tmp_path, monkeypatch):
    """旧环境报告残留，即使已不就绪，也要重试清理，不能绕过旧会话。"""
    w, old = station
    launch = Mock(return_value=True)
    session, _ = _session(tmp_path, monkeypatch, launch)
    cleanup = Mock(side_effect=[CleanupReport(errors=("未确认释放",)), CleanupReport()])
    monkeypatch.setattr(w._environment, "cleanup", cleanup)
    old.ready = False
    w._simulation.choose()
    _wait_for(lambda: w._cleanup_thread is None)
    assert w._ros is old and not w._simulation.restricted
    launch.assert_not_called()
    assert w.auto_connect_checkbox.isEnabled() and w.login_autostart_checkbox.isEnabled()
    assert all(w._page_buttons[key].isEnabled() for key in ("upstream", "camera", "files"))
    w._simulation.choose()
    _wait_for(lambda: w._ros is session)
    assert cleanup.call_count == 2
    launch.assert_called_once()
