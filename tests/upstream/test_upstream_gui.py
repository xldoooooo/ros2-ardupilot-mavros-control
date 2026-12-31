"""upstream 闭环的 Qt 交互回归；使用共享替身，不连接实机。"""

from __future__ import annotations

import math
from dataclasses import replace
from unittest.mock import patch

import pytest
from PySide6.QtCore import Qt
from PySide6.QtGui import QTextCursor
from PySide6.QtTest import QTest

from ground_station_core.config import LINE_FOLLOW_PROTOCOL
from ground_station_core.models import CommandResult, FlightMode, MotionGuardMode
from ground_station_core.qt_ui.upstream_panel import (
    RawFramePanel,
    UpstreamCommunicationPanel,
)
from ground_station_core.upstream.journal import RawFrameJournal
from ground_station_core.upstream.mapping import parse_command
from tests.support.qt import (
    _application,
    _close_window,
    _connect_simulation,
    _FakeUpstreamService,
    _operational_snapshot,
    _window,
)


def test_land_button_and_upstream_land_bypass_pending_and_workflow_locks(make_window) -> None:
    """LAND 请求未终结或 UI 工作流正忙时仍可安全重发。"""
    landing = replace(_operational_snapshot(armed=True), active_mode=FlightMode.LAND)
    window, ros = make_window(landing)
    try:
        window._environment_active = True
        window._connection_mode = "simulation"
        window._workflow.cleanup_started()
        window._task.queued("land")
        window._refresh()

        assert window.operations.land_button.isEnabled()
        window._land()
        assert ros.calls == [("land", None)]
        assert window.operations.land_button.isEnabled()

        command = parse_command({"clientNo": "UAV01001", "type": 1, "commandNo": "06"}, "UAV01001")
        window._handle_upstream_command(command)
        assert ros.calls == [("land", None), ("land", None)]
    finally:
        _close_window(window)


@pytest.mark.parametrize("navigation_frame,landing_x", [("odom", 0.0), ("map", 2.0)])
def test_inspection_standby_locks_takeoff_until_sequence_really_completes(
    navigation_frame, landing_x, tmp_path, monkeypatch, make_window,
) -> None:
    """03 保留落地延时，机库外的 map 末点也能接续下一轮巡检。"""
    if navigation_frame == "map":
        # 此例验证原有无校准地图任务；默认三 Tag 方案不适用于 map。
        from ground_station_core.upstream import route_adapter
        (tmp_path / "default.yaml").write_text("name: 无校准航线\n", encoding="utf-8")
        monkeypatch.setattr(route_adapter, "PROFILE_DIRECTORY", tmp_path)
    window, ros = make_window(replace(
        _operational_snapshot(armed=False), navigation_frame=navigation_frame,
    ))
    execute = parse_command({"clientNo": "UAV01001", "type": 1, "commandNo": "03"}, "UAV01001")
    try:
        _connect_simulation(window)
        window.waypoints.replace_waypoints(((1.0, 0.0, 0.5, 0.0),), "组合锁测试")
        window._handle_upstream_command(execute)

        ros.results.append(CommandResult(1, 1, "takeoff", True, "起飞完成"))
        ros.current_snapshot = replace(
            _operational_snapshot(armed=True), navigation_frame=navigation_frame,
        )
        window._refresh()
        assert ros.calls[-1][0] == "waypoints"

        ros.results.append(CommandResult(2, 2, "waypoints", True, "巡检完成"))
        window._refresh()
        assert ros.calls[-1][0] == "land"
        assert window._upstream_sequence is not None
        assert window._upstream_sequence.ticket == 3

        # 组合 LAND 中人工重发会覆盖机载 ticket，GUI 必须跟随新 ticket，
        # 否则落地后会永久停在“组合动作正在执行”。
        window._land()
        assert window._upstream_sequence.ticket == 4
        assert ("landing", 4) in window._upstream.calls

        ros.results.append(CommandResult(3, 4, "land", True, "降落完成"))
        ros.current_snapshot = replace(
            _operational_snapshot(armed=False),
            navigation_frame=navigation_frame,
            x=landing_x,
        )
        window._refresh()
        assert window._upstream_sequence is not None
        assert window._upstream_sequence.phase == "standby"
        assert not window.operations.takeoff_button.isEnabled()

        calls_before_retry = len(ros.calls)
        window._handle_upstream_command(execute)
        assert len(ros.calls) == calls_before_retry
        assert "组合动作正在执行" in window.activity_banner.message_label.text()

        with patch("ground_station_core.qt_ui.main_window.time") as clock:
            clock.monotonic.return_value = window._upstream_sequence.standby_not_before
            window._refresh()
        assert window._upstream_sequence is None
        window._refresh()
        assert window.operations.takeoff_button.isEnabled()

        next_task = parse_command({
            "clientNo": "UAV01001", "type": 1, "commandNo": "02",
            "taskPoints": [{
                "index": 9, "x": 3.0, "y": 0.0, "z": 0.5,
                "forwardAngle": 0, "cameraAngle": 1495, "photoNo": "round-2",
            }],
        }, "UAV01001", navigation_frame)
        window._handle_upstream_command(next_task)
        window._handle_upstream_command(execute)
        assert ros.calls[-1][0] == "takeoff"
        assert window._upstream_sequence.phase == "takeoff"
        assert window._upstream_sequence.plan.point_indexes == ((9, 0, 0) if navigation_frame == "odom" else (9,))
        assert window._upstream_sequence.plan.photo_nos == (("round-2", "", "") if navigation_frame == "odom" else ("round-2",))
    finally:
        _close_window(window)


@pytest.mark.parametrize("strategy, guard", [(0, MotionGuardMode.MONITOR), (3, MotionGuardMode.ENFORCE)])
def test_upstream_commands_route_only_to_active_environment_and_sync_gui(strategy, guard) -> None:
    """03 按可靠终态推进巡检；05 与 07 共用紧急降落和待机阶段。"""
    window, ros = _window(replace(_operational_snapshot(armed=False), line_follow_protocol=LINE_FOLLOW_PROTOCOL))
    upstream = window._upstream
    task = parse_command(
        {
            "clientNo": "UAV01001", "type": 1,
            "commandNo": "02",
            "taskPoints": [
                {
                    "index": 8,
                    "x": 1.0,
                    "y": 2.0,
                    "z": 1.5,
                    "forwardAngle": 90,
                    "cameraAngle": 1495,
                    "photoNo": 1,
                }
            ],
        },
        "UAV01001",
    )
    try:
        # 上位机可独立连接，但没有仿真/实机会话时不能产生任何 ROS 动作。
        window._handle_upstream_command(task)
        assert not window.waypoints.waypoints
        assert not ros.calls
        assert not window._task.inspection.point_indexes

        _connect_simulation(window)
        window.waypoints.strategy_combo.setCurrentIndex(strategy)
        combo = window.waypoints.motion_guard_combo
        combo.setCurrentIndex(combo.findData(guard))
        window._handle_upstream_command(task)
        assert window.waypoints.table.rowCount() == 1
        assert window.waypoints.waypoints[0][:3] == (1.0, 2.0, 1.5)
        assert math.isclose(window.waypoints.waypoints[0][3], math.pi / 2.0)
        assert ("staged", None) in upstream.calls
        ignored_logs = [
            event
            for event in window.event_log.snapshot()
            if "已保存点号和 photoNo" in event.message
        ]
        assert len(ignored_logs) == 1

        execute = parse_command({"clientNo": "UAV01001", "type": 1, "commandNo": "03"}, "UAV01001")
        window._handle_upstream_command(execute)
        assert ros.calls[-1] == (
            "takeoff",
            (window.operations.takeoff_altitude(), strategy, 2, 1, guard),
        )
        assert not any(call[0] == "waypoints" for call in ros.calls)
        assert window._upstream_sequence is not None
        assert window._upstream_sequence.phase == "takeoff"

        return_home = parse_command(
            {"clientNo": "UAV01001", "type": 1, "commandNo": "05"}, "UAV01001"
        )
        calls_before_return = len(ros.calls)
        window._handle_upstream_command(return_home)
        assert len(ros.calls) == calls_before_return
        assert window._upstream_sequence.phase == "takeoff"

        # 只有起飞可靠终态到达后才下发巡检航点。
        ros.results.append(CommandResult(1, 1, "takeoff", True, "起飞完成"))
        ros.current_snapshot = replace(
            _operational_snapshot(armed=True), active_command_sequence=1, line_follow_protocol=LINE_FOLLOW_PROTOCOL,
            flight_strategy=strategy, locked_motion_guard=guard,
        )
        window._refresh()
        assert ros.calls[-1][0] == "waypoints"
        assert ros.calls[-1][1][1] == strategy
        assert ros.calls[-1][1][4] == ("1", "", "")
        assert ros.calls[-1][1][5] == guard
        assert window._waypoint_running
        assert ("mission", (2, "inspection", (8, 0, 0))) in upstream.calls
        assert upstream.mission_waypoints == window._upstream_sequence.plan.waypoints
        assert upstream.mission_photo_nos == ("1", "", "")
        assert upstream.mission_waypoints[0].is_inspection
        assert [p.calibration_tag_id for p in upstream.mission_waypoints] == [7, 8, 1]
        assert all(p.is_calibration and not p.is_inspection for p in upstream.mission_waypoints[1:])
        assert not window.waypoints.send_button.isEnabled()

        # 巡检航点终态后立即在末点进入 LAND。
        ros.results.append(CommandResult(2, 2, "waypoints", True, "巡检航点完成"))
        ros.current_snapshot = replace(
            ros.current_snapshot,
            active_mode=FlightMode.HOVER,
            active_command_sequence=2,
        )
        window._refresh()
        assert ros.calls[-1][0] == "land"
        assert ("landing", 3) in upstream.calls

        # 巡检降落后的 60 s 参数化等待不能被提前释放。
        ros.results.append(CommandResult(3, 3, "land", True, "降落完成"))
        ros.current_snapshot = _operational_snapshot(armed=False)
        window._refresh()
        assert window._upstream_sequence is not None
        assert window._upstream_sequence.phase == "standby"
        assert window._upstream_sequence.standby_not_before > 0.0
        with patch("ground_station_core.qt_ui.main_window.time") as clock:
            clock.monotonic.return_value = window._upstream_sequence.standby_not_before
            window._refresh()
        assert window._upstream_sequence is None
        assert ("standby_release", None) in upstream.calls

        # 05 暂时直接紧急降落，保留已下发的巡检航点列表。
        ros.current_snapshot = _operational_snapshot(armed=True)
        window._refresh()
        points_before_return = window.waypoints.waypoints
        window._handle_upstream_command(return_home)
        assert ros.calls[-1][0] == "land"
        assert window.waypoints.waypoints == points_before_return
        assert window._upstream_sequence.kind == "emergency"
        assert ("landing", 4) in upstream.calls
        assert not any(name == "mission" and args[1] == "return"
                       for name, args in upstream.calls)

        ros.results.append(CommandResult(4, 4, "land", True, "原地降落完成"))
        ros.current_snapshot = _operational_snapshot(armed=False)
        window._refresh()
        assert window._upstream_sequence is None

        ros.current_snapshot = _operational_snapshot(armed=True)
        window._refresh()
        emergency_land = parse_command(
            {"clientNo": "UAV01001", "type": 1, "commandNo": "07"}, "UAV01001"
        )
        window._handle_upstream_command(emergency_land)
        assert ros.calls[-1][0] == "land"
        assert ("landing", 5) in upstream.calls
        assert window._upstream_sequence is not None
        assert window._upstream_sequence.kind == "emergency"
        assert window.operations.land_button.isEnabled()
    finally:
        _close_window(window)


def test_upstream_command_06_reuses_normal_land_path(make_window) -> None:
    """新增 06 接口复用原降落门控与可靠 ticket，不建立第二套控制实现。"""
    window, ros = make_window(_operational_snapshot(armed=True))
    upstream = window._upstream
    try:
        _connect_simulation(window)
        normal_land = parse_command(
            {"clientNo": "UAV01001", "type": 1, "commandNo": "06"}, "UAV01001"
        )
        window._handle_upstream_command(normal_land)
        assert ros.calls[-1][0] == "land"
        assert ("landing", 1) in upstream.calls
        assert window.operations.land_button.isEnabled()
    finally:
        _close_window(window)


@pytest.mark.parametrize("number", ["05", "07"])
def test_simulation_emergency_land_releases_standby_outside_hangar(number, make_window) -> None:
    """仿真05/07在任意末点落地均可接续下一轮，实机规则不变。"""
    window, ros = make_window(replace(_operational_snapshot(armed=True), x=2.0))
    upstream = window._upstream
    try:
        _connect_simulation(window)
        emergency_land = parse_command(
            {"clientNo": "UAV01001", "type": 1, "commandNo": number}, "UAV01001"
        )
        window._handle_upstream_command(emergency_land)
        assert window._upstream_sequence is not None
        assert window._upstream_sequence.kind == "emergency"

        ros.results.append(CommandResult(1, 1, "land", True, "机库外降落完成"))
        ros.current_snapshot = replace(_operational_snapshot(armed=False), x=2.0)
        window._refresh()
        assert window._upstream_sequence is None
        assert upstream.calls.count(("standby_release", None)) == 1
    finally:
        _close_window(window)


def test_low_power_and_abnormal_states_drive_return_and_recovery_sequences(make_window) -> None:
    """仿真忽略低电量自动返航，其他异常恢复保持原流程。"""
    low_window, low_ros = make_window(_operational_snapshot(armed=True))
    low_upstream = low_window._upstream
    try:
        low_upstream.connected = True
        _connect_simulation(low_window)
        low_upstream.low_power_return_required = True
        low_window._refresh()

        waypoint_calls = [call for call in low_ros.calls if call[0] == "waypoints"]
        assert waypoint_calls == []
        assert low_window._upstream_sequence is None
    finally:
        _close_window(low_window)

    abnormal_snapshot = replace(
        _operational_snapshot(armed=True),
        vehicle_abnormal=True,
        vehicle_abnormal_reason="航点连续入点失败 10 次",
    )
    window, ros = make_window(abnormal_snapshot)
    upstream = window._upstream
    try:
        upstream.connected = True
        _connect_simulation(window)
        assert ros.calls[-1][0] == "waypoints"
        assert window.mode_badge.value_label.text() == "无人机状态异常"
        assert window._upstream_sequence is not None
        assert window._upstream_sequence.kind == "abnormal"

        ros.results.append(CommandResult(1, 1, "waypoints", True, "异常返航点完成"))
        window._refresh()
        assert ros.calls[-1][0] == "land"

        ros.results.append(CommandResult(2, 2, "land", True, "异常返航降落完成"))
        ros.current_snapshot = replace(
            _operational_snapshot(armed=False),
            vehicle_abnormal=True,
            vehicle_abnormal_reason=abnormal_snapshot.vehicle_abnormal_reason,
        )
        window._refresh()
        assert ros.calls[-1][0] == "clear_abnormal"
        assert window._upstream_sequence is not None
        assert window._upstream_sequence.phase == "clear_abnormal"

        ros.results.append(
            CommandResult(3, 3, "clear_abnormal", True, "异常状态已清除")
        )
        ros.current_snapshot = _operational_snapshot(armed=False)
        window._refresh()
        assert window._upstream_sequence is None
        assert ("standby_release", None) in upstream.calls
    finally:
        _close_window(window)


def test_disconnected_upstream_disables_low_power_and_abnormal_auto_return(make_window) -> None:
    """WebSocket 断线时仿真和实机都不得由两类状态下发飞行命令。"""
    low_window, low_ros = make_window(_operational_snapshot(armed=True))
    low_upstream = low_window._upstream
    try:
        _connect_simulation(low_window)
        low_upstream.low_power_return_required = True
        low_window._refresh()

        assert low_upstream.snapshot().connected is False
        assert not any(call[0] in {"waypoints", "land"} for call in low_ros.calls)
        assert low_window._upstream_sequence is None
    finally:
        _close_window(low_window)

    abnormal_snapshot = replace(
        _operational_snapshot(armed=True),
        vehicle_abnormal=True,
        vehicle_abnormal_reason="航点连续入点失败 10 次",
    )
    abnormal_window, abnormal_ros = make_window(abnormal_snapshot)
    try:
        abnormal_window._environment_active = True
        abnormal_window._connection_mode = "hardware"
        abnormal_window._refresh()

        assert abnormal_window._upstream.snapshot().connected is False
        assert not any(call[0] in {"waypoints", "land"} for call in abnormal_ros.calls)
        assert abnormal_window._upstream_sequence is None
    finally:
        _close_window(abnormal_window)


def test_connected_hardware_only_reports_low_power_and_abnormal_states(make_window) -> None:
    """WebSocket 在线实机两类触发只告警一次，TODO 分支不操作飞机。"""
    snapshot = replace(
        _operational_snapshot(armed=True),
        vehicle_abnormal=True,
        vehicle_abnormal_reason="航点连续入点失败 10 次",
    )
    window, ros = make_window(snapshot)
    upstream = window._upstream
    try:
        upstream.connected = True
        upstream.low_power_return_required = True
        window._environment_active = True
        window._connection_mode = "hardware"

        window._refresh()
        window._refresh()

        assert not any(call[0] in {"waypoints", "land"} for call in ros.calls)
        assert window._upstream_sequence is None
        messages = [event.message for event in window.event_log.snapshot()]
        assert sum("实机低电量" in message for message in messages) == 1
        assert sum("实机无人机状态异常" in message for message in messages) == 1
        assert "未执行自动返航或降落" in window.activity_banner.message_label.text()
    finally:
        _close_window(window)


def test_upstream_panel_exposes_configuration_mapping_raw_frames_and_json() -> None:
    """面板同步新语义，支持原始帧搜索并在关闭时保存输入。"""
    window, _ros = _window(_operational_snapshot(armed=False))
    upstream = window._upstream
    try:
        upstream.journal.append("RX", '{"type":"SYSTEM"}')
        QTest.mouseClick(window.upstream_panel_button, Qt.MouseButton.LeftButton)
        _application().processEvents()
        panel = window._upstream_panel
        assert panel is not None and panel.isVisible()
        assert panel is window._tool_pages["upstream"]
        assert not panel.isWindow() and panel.window() is window
        assert not hasattr(panel, "window_title_bar")
        assert not hasattr(panel, "_window_shadow")
        assert [panel.tabs.tabText(index) for index in range(panel.tabs.count())] == [
            "连接配置",
            "指令映射",
            "原始报文",
            "JSON 格式",
        ]
        assert panel.url_input.text() == "ws://127.0.0.1:8581/ws"
        assert panel.client_no_input.text() == "UAV01001"
        assert panel.mapping_table.rowCount() == 6
        panel._poll()
        assert '{"type":"SYSTEM"}' in panel.raw_log.toPlainText()
        panel.tabs.setCurrentIndex(2)
        panel.raw_search_input.setText("SYSTEM")
        QTest.mouseClick(panel.raw_search_button, Qt.MouseButton.LeftButton)
        assert panel.raw_log.textCursor().selectedText() == "SYSTEM"
        json_guide = panel.json_text.toPlainText()
        assert "0C: WebSocket 在线时上报低电量" in json_guide
        assert "在线实机当前只提示地面站（TODO）" in json_guide
        assert "断线不触发动作" in json_guide
        assert "03: 起飞至设定高度" in json_guide
        assert "08: 仅巡检航点全部完成时发送" in json_guide
        assert "无人机异常: WebSocket 在线仿真执行返航降落" in json_guide
        for command_no in ("01", "02", "03", "05", "06", "07"):
            assert f"接收命令 {command_no}（BROADCAST）" in json_guide
        for status_no in (
            "01",
            "02",
            "03",
            "05",
            "07",
            "08",
            "09",
            "0A",
            "0B",
            "0C",
        ):
            assert f"状态 {status_no}" in json_guide
        panel.url_input.setText("ws://10.0.0.8:8581/ws")
        panel.client_no_input.setText("UAV02002")
        window.flight_panel_button.click()
        assert not panel.isVisible()
        window.upstream_panel_button.click()
        assert window._upstream_panel is panel
        assert panel.tabs.currentIndex() == 2
        assert panel.client_no_input.text() == "UAV02002"
        assert not any(call[0] in {"disconnect", "save"} for call in upstream.calls)
    finally:
        _close_window(window)
    assert ("save", ("ws://10.0.0.8:8581/ws", "UAV02002")) in upstream.calls


def test_upstream_panel_is_independent_and_minimizable() -> None:
    """通讯面板保持独立层级，并自行绘制可缩放、可最小化的窗口阴影。"""
    from tests.support.qt import _wait_for

    app = _application()
    panel = UpstreamCommunicationPanel(_FakeUpstreamService())
    try:
        assert panel.width() <= panel.screen().availableGeometry().width()
        assert panel.height() <= panel.screen().availableGeometry().height()
        panel.resize(911, 512)
        panel.show()
        panel.tabs.setCurrentIndex(2)
        app.processEvents()
        assert panel.height() <= 512 and panel.width() <= 911
        for button in (panel.minimize_button, panel.close_button, panel.frames.clear_raw_button):
            assert button.isVisible() and button.visibleRegion().boundingRect() == button.rect()
        assert panel is not None and panel.isVisible()
        assert panel.parentWidget() is None
        assert panel.windowType() == Qt.WindowType.Window
        assert panel.windowFlags() & Qt.WindowType.WindowMinimizeButtonHint
        assert panel.windowFlags() & Qt.WindowType.FramelessWindowHint
        assert not panel.windowFlags() & Qt.WindowType.WindowStaysOnTopHint
        assert panel.testAttribute(Qt.WidgetAttribute.WA_TranslucentBackground)
        assert panel.windowHandle() is not None
        assert panel.windowHandle().transientParent() is None
        assert panel.outer_window_frame.graphicsEffect() is panel._window_shadow
        assert panel._window_shadow.blurRadius() == 30.0
        assert panel._window_shadow.offset().y() == 3.0
        assert panel.contentsMargins().left() == panel._SHADOW_MARGIN + 1
        assert panel.outer_window_frame.geometry() == panel.rect().adjusted(
            panel._SHADOW_MARGIN,
            panel._SHADOW_MARGIN,
            -panel._SHADOW_MARGIN,
            -panel._SHADOW_MARGIN,
        )
        shadow_pixel = (
            panel.grab()
            .toImage()
            .pixelColor(panel._SHADOW_MARGIN - 4, panel.height() // 2)
        )
        assert 0 < shadow_pixel.alpha() < 255

        panel.showMaximized()
        _wait_for(lambda: panel.isMaximized() and panel.contentsMargins().left() == 1)
        assert panel.isMaximized()
        assert panel.contentsMargins().left() == 1
        assert not panel._window_shadow.isEnabled()
        assert panel.maximize_button.toolTip() == "还原"
        panel.showNormal()
        _wait_for(lambda: not panel.isMaximized() and panel.contentsMargins().left() == panel._SHADOW_MARGIN + 1)
        assert panel.contentsMargins().left() == panel._SHADOW_MARGIN + 1
        assert panel._window_shadow.isEnabled()

        panel.showMinimized()
        _wait_for(panel.isMinimized)
        assert panel.isMinimized()

        panel.showNormal()
        _application().processEvents()
        _wait_for(lambda: panel.isVisible() and not panel.isMinimized())
        assert panel.isVisible()
        assert not panel.isMinimized()
    finally:
        panel.close()


def test_hidden_upstream_panel_pauses_ui_and_catches_up_without_disconnect() -> None:
    """隐藏只暂停显示，恢复时补齐报文且不改变后台连接。"""
    window, _ros = _window(_operational_snapshot(armed=False))
    upstream = window._upstream
    upstream.connected = True
    try:
        window._open_upstream_panel()
        panel = window._upstream_panel
        assert panel is not None and panel._timer.isActive()
        window.flight_panel_button.click()
        assert not panel._timer.isActive()
        upstream.journal.append("RX", "received while hidden")
        assert "received while hidden" not in panel.raw_log.toPlainText()
        window.upstream_panel_button.click()
        _application().processEvents()
        assert panel._timer.isActive()
        assert panel.raw_log.toPlainText().count("received while hidden") == 1
        assert upstream.connected
        assert not any(call[0] in {"disconnect", "stop"} for call in upstream.calls)
    finally:
        _close_window(window)


def test_raw_frame_cursor_survives_eviction_and_clear() -> None:
    """清空只丢历史，继续沿用读者持有的上一帧序号。"""
    journal = RawFrameJournal(max_frames=2)
    assert journal.frames_after(0) == ()
    first = journal.append("RX", "1")
    second = journal.append("TX", "2")
    third = journal.append("RX", "3")
    assert journal.frames_after(first.sequence) == (second, third)
    assert journal.frames_after(third.sequence) == ()
    assert journal.frames_after(third.sequence + 1) == ()
    assert journal.frames_after(0) == (second, third)
    journal.clear()
    assert journal.frames_after(0) == ()
    fourth = journal.append("TX", "4")
    assert fourth.sequence == third.sequence + 1
    assert journal.frames_after(third.sequence) == (fourth,)


def test_shared_raw_views_keep_filters_pause_gaps_and_clear_separate() -> None:
    """两视图独立阅读，缓冲淘汰明确报缺，显式共享清空同步隐藏视图。"""
    _application()
    journal = RawFrameJournal(max_frames=2)
    left = RawFramePanel(journal)
    right = RawFramePanel(journal)
    left.resize(857, 100)
    left.show()
    right.show()
    try:
        raw = '  {"topic":"uav/A","data":{"id":"ABC", "commandNo":"02"}}  '
        journal.append("RX", raw)
        journal.append("TX", "非 JSON <值>\n原文")
        left.poll()
        right.poll()
        left.direction.setCurrentIndex(left.direction.findData("RX"))
        for field, needle in (("commandNo", "02"), ("id", "abc"), ("topic", "uav/A")):
            left.field.setCurrentIndex(left.field.findData(field))
            left.filter_input.setText(needle)
            assert raw in left.raw_log.toPlainText()
            assert "非 JSON" not in left.raw_log.toPlainText()
        left.records.original_button.click()
        assert left.records.original.toPlainText() == raw
        assert "非 JSON <值>\n原文" in right.raw_log.toPlainText()
        left.pause_button.click()
        for index in range(4):
            journal.append("RX", f"未读 {index}")
        left.poll()
        right.poll()
        assert "未读 4" in left.counter.text()
        assert "未读 3" not in left.raw_log.toPlainText()
        assert "未读 3" in right.raw_log.toPlainText()
        left.filter_input.clear()
        assert raw in left.raw_log.toPlainText()
        left.pause_button.click()
        assert "缺失 2" in left.counter.text()
        assert left.raw_log.toPlainText().count("未读 3") == 1
        assert left.clear_menu_button.isVisible()
        clear_local, clear_shared = left.clear_menu_button.menu().actions()
        clear_local.trigger()
        left.direction.setCurrentIndex(0)
        assert left.raw_log.toPlainText() == ""
        assert len(journal.snapshot()) == 2
        assert "未读 3" in right.raw_log.toPlainText()
        right.pause_button.click()
        right.hide()
        clear_shared.trigger()
        assert not journal.snapshot()
        assert right.raw_log.toPlainText() == ""
        journal.append("TX", "重新开始")
        right.show()
        right.pause_button.click()
        assert right.raw_log.toPlainText().count("重新开始") == 1
    finally:
        left.close()
        right.close()


def test_upstream_draft_does_not_override_active_identity_or_validation_error(monkeypatch) -> None:
    """输入只改预览主题；轮询保留生效值和上次提交的错误。"""
    _application()
    service = _FakeUpstreamService()
    panel = UpstreamCommunicationPanel(service)
    panel.show()

    def refuse(*_args):
        raise ValueError("不可用地址")

    monkeypatch.setattr(service, "connect", refuse)
    try:
        panel.client_no_input.setText("NEW")
        panel.url_input.setText("error")
        panel.connect_button.click()
        panel._poll()
        assert panel.active_client.text() == "UAV01001"
        assert panel.active_command.text() == "drone/UAV01001/command"
        assert panel.command_topic_label.text() == "drone/NEW/command"
        assert panel.configuration_notice.isVisible()
        assert "不可用地址" in panel.configuration_notice.text()
        guide = panel.json_text.toPlainText()
        assert "返回原点起飞高度" not in guide
        assert "保留 photoNo" in guide
        assert "pointPic" in guide and "videoPath" in guide
        for mapping in service.command_mappings:
            assert mapping.local_effect in guide
    finally:
        panel.close()


@pytest.mark.parametrize("embedded", [False, True])
def test_closing_unedited_panel_never_persists_runtime_station(embedded) -> None:
    """切换会话销毁面板时，临时地址和编号不能覆盖原有偏好。"""
    _application()
    service = _FakeUpstreamService()
    panel = UpstreamCommunicationPanel(service, embedded=embedded)
    panel.show()
    try:
        if embedded:
            panel.url_input.setText("ws://example.invalid/ws")
            panel.url_input.setText(service.snapshot().url)
        panel._poll()
    finally:
        panel.close()
    assert not service.calls


@pytest.mark.parametrize("edit_again", [False, True])
def test_connection_buttons_apply_only_on_request_and_keep_disconnect_separate(edit_again) -> None:
    """草稿编辑不触发重连。连接、重启和断开只调用对应的通讯服务入口。"""
    _application()
    service = _FakeUpstreamService()
    service.connected = True
    panel = UpstreamCommunicationPanel(service)
    panel.show()
    try:
        draft = ("ws://example.invalid/ws", "UAV00003")
        panel.url_input.setText(f" {draft[0]} ")
        panel.client_no_input.setText(draft[1])
        assert not service.calls
        assert "未生效" in panel.pending_label.text()
        panel.connect_button.click()
        panel.restart_button.click()
        panel.disconnect_button.click()
        assert service.calls == [("connect", draft), ("restart", draft), ("disconnect", None)]
        if edit_again:
            panel.client_no_input.setText("NEXT")
    finally:
        panel.close()
    assert service.calls[3:] == ([("save", (draft[0], "NEXT"))] if edit_again else [])


def test_raw_frame_click_selection_and_embedded_shortcut_isolation(monkeypatch) -> None:
    """同一帧在嵌入页和底部页都能点击整行，阅读期间不发送飞行快捷命令。"""
    from types import SimpleNamespace

    from PySide6.QtWidgets import QApplication

    copied = []
    monkeypatch.setattr(QApplication, "clipboard", lambda: SimpleNamespace(setText=copied.append))
    window, ros = _window(_operational_snapshot(armed=True))
    try:
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()
        journal = window._upstream.journal
        payload = '  {"commandNo":"02",\n "id":"one"}  '
        journal.append("RX", payload)
        journal.append("TX", "other frame")
        window._refresh()
        assert "RX" not in window.upstream_panel_button.text() and "TX" not in window.upstream_panel_button.text()
        for frame in journal.frames_after(0):
            assert f"{frame.direction} {frame.timestamp:%H:%M:%S}" in window.upstream_panel_button.toolTip()
        for index in range(2):
            if index == 0:
                window.log_buttons[1].click()
                view = window.frame_panel
            else:
                window.upstream_panel_button.click()
                panel = window._upstream_panel
                panel.tabs.setCurrentIndex(2)
                view = panel.frames
            _application().processEvents()
            view.poll()
            cursor = view.raw_log.document().find("commandNo")
            cursor.setPosition(cursor.selectionStart() + 1)
            view.raw_log.setTextCursor(cursor)
            QTest.mouseClick(
                view.raw_log.viewport(), Qt.MouseButton.LeftButton,
                pos=view.raw_log.cursorRect(cursor).center(),
            )
            assert view.raw_log.extraSelections()
            selected = view.raw_log.textCursor().selectedText()
            assert "commandNo" in selected and "one" in selected and "RX" in selected
            assert "other frame" not in selected
            assert window._focus_is_input()
            QTest.keyClick(view.raw_log, Qt.Key.Key_Space)
            view.records.original_button.click()
            assert view.records.original.toPlainText() == payload
            view.records.copy_button.click()
            assert copied[-1] == payload
            view.records.original.setFocus()
            QTest.keyClick(view.records.original, Qt.Key.Key_W)
            assert window._focus_is_input()
            assert not ros.calls
            journal.append("TX", f"later {index}")
            view.poll()
            assert view.raw_log.textCursor().selectedText() == selected
        window.flight_panel_button.click()
        assert window.log_pages.currentWidget() is window.frame_panel
        assert window.frame_panel.records.original.toPlainText() == payload
    finally:
        _close_window(window)


def test_json_index_jumps_to_complete_selected_example_and_tracks_input() -> None:
    """目录定位对应 JSON，编号变化后重建示例，生效连接不受影响。"""
    app = _application()
    panel = UpstreamCommunicationPanel(_FakeUpstreamService())
    panel.show()
    try:
        panel.tabs.setCurrentIndex(3)
        panel.client_no_input.setText("NEW")
        app.processEvents()
        for row in (1, 4, panel.example_index.count() - 1):
            panel.example_index.setCurrentRow(row)
            cursor = panel.json_text.textCursor()
            assert panel.example_index.currentItem().text() in cursor.block().text()
            cursor.movePosition(QTextCursor.MoveOperation.NextBlock)
            assert cursor.block().text().strip() == "{"
        assert "drone/NEW/status" in panel.json_text.toPlainText()
        assert panel.active_client.text() == "UAV01001"
    finally:
        panel.close()
