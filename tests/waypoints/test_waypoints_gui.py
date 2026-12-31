"""waypoints 闭环的 Qt 交互回归；使用共享替身，不连接实机。"""

from __future__ import annotations

from tests.support.qt import (
    _FakeEnvironment,
    _application,
    _close_window,
    _connect_simulation,
    _local_preview_sources,
    _operational_snapshot,
    _window,
    _window_factory,
)
import math
import pytest
import time
from concurrent.futures import Future
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
from PySide6.QtCore import QMimeData, QPoint, QPointF, Qt, QTimer, QUrl
from PySide6.QtGui import QDragEnterEvent, QDropEvent
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QMessageBox, QProgressBar
from ground_station_core.config import INTERFACE_VERSION, LINE_FOLLOW_PROTOCOL, PROJECT_ROOT, SIMULATION_DOMAIN_ID
from ground_station_core.event_log import LogLevel
from ground_station_core.command_results import poll_services
from ground_station_core.models import CommandResult, FlightMode, MotionGuardMode, MotionGuardState
from ground_station_core.qt_ui import main_window
from ground_station_core.qt_ui.widgets import NoWheelDoubleSpinBox
from ground_station_core.ros_controller import GroundStationRosController
from ground_station_core.waypoint_io import RouteTag, Waypoint, load_route_file


def test_add_current_waypoint_uses_displayed_pose_and_rejects_invalid_pose() -> None:
    """实测点击追加原始实际位姿，保留旧点与输入值，失效时禁止打点。"""
    pose = (1.23456, -2.34567, -0.01234, -1.23456)
    snapshot = replace(
        _operational_snapshot(armed=False),
        x=pose[0],
        y=pose[1],
        z=pose[2],
        yaw=pose[3],
        target_x=99.0,
    )
    window, ros = _window(snapshot)
    try:
        panel = window.waypoints
        assert not panel.add_current_button.isEnabled()
        window._environment_active = True
        window._connection_mode = "hardware"
        window._refresh()
        panel.add_button.click()
        original = panel.waypoints
        calls = list(ros.calls)
        # 后端变化尚未渲染时，应记录用户眼前那一帧。
        ros.current_snapshot = replace(snapshot, x=8.76543)
        panel.add_current_button.click()
        assert panel.waypoints == original + (Waypoint(*pose),)
        assert panel.x_input.value() == 0.0
        assert panel.table.currentRow() == 1
        assert panel.add_current_button.width() == panel.add_current_button.height()
        assert panel.add_current_button.x() > panel.add_button.x()
        assert not panel.add_current_button.icon().isNull()
        assert ros.calls == calls
        window._refresh()
        panel.add_current_button.click()
        assert panel.waypoints[-1] == Waypoint(8.76543, *pose[1:])
        count = len(panel.waypoints)
        for invalid in (
            replace(snapshot, local_position_valid=False),
            replace(snapshot, onboard_available=False),
            replace(snapshot, connected=False),
            replace(snapshot, yaw=float("nan")),
        ):
            ros.current_snapshot = invalid
            window._refresh()
            assert not panel.add_current_button.isEnabled()
            panel.add_current_button.click()
            assert len(panel.waypoints) == count
    finally:
        _close_window(window)


def test_environment_session_gates_start_buttons_and_waypoint_widgets() -> None:
    """无会话时航点组件全禁用；会话建立后禁用双启动入口、原点齿轮并互斥启用关闭按钮。"""
    window, _ros = _window(_operational_snapshot(armed=False))
    try:
        assert window.operations.simulation_button.isEnabled()
        assert window.operations.hardware_button.isEnabled()
        assert window.operations.communication_test_button.isEnabled()
        assert window.operations.origin_settings_button.isEnabled()
        assert not window.operations.stop_simulation_button.isEnabled()
        assert not window.operations.disconnect_hardware_button.isEnabled()
        assert not window.waypoints.x_input.isEnabled()
        assert not window.waypoints.add_button.isEnabled()
        assert not window.waypoints.import_button.isEnabled()
        assert not window.waypoints.export_button.isEnabled()
        assert not window.preview.fit_button.isEnabled()
        assert not window.waypoints.send_button.isEnabled()
        assert not window.waypoints.table.isEnabled()

        _connect_simulation(window)
        window._refresh()
        assert window._environment_active
        assert window._connection_mode == "simulation"
        assert not window.operations.simulation_button.isEnabled()
        assert not window.operations.hardware_button.isEnabled()
        assert not window.operations.communication_test_button.isEnabled()
        assert not window.operations.origin_settings_button.isEnabled()
        assert window.operations.stop_simulation_button.isEnabled()
        assert not window.operations.disconnect_hardware_button.isEnabled()
        assert window.waypoints.x_input.isEnabled()
        assert window.waypoints.add_button.isEnabled()
        assert window.waypoints.import_button.isEnabled()
        assert not window.waypoints.export_button.isEnabled()
        assert not window.preview.fit_button.isEnabled()
        assert not window.waypoints.send_button.isEnabled()
    finally:
        _close_window(window)


def test_waypoint_configuration_defaults_and_airborne_lock() -> None:
    """飞行前三项选择可编辑，解锁后锁定当前组合。"""
    from ground_station_core.models import (
        WaypointFlightStrategy,
        WaypointReferenceGenerator,
        WaypointTrackingController,
    )

    window, ros = _window(_operational_snapshot(armed=False))
    try:
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()
        assert window.waypoints.add_button.isEnabled()
        window.waypoints.add_button.click()
        window.waypoints.x_input.setValue(2.0)
        window.waypoints.add_button.click()
        window._refresh()
        assert not window.waypoints.send_button.isEnabled()
        assert window.waypoints.strategy_combo.isEnabled()
        assert window.waypoints.mode_combo.isEnabled()
        assert window.waypoints.mode_combo.currentText() == "轨迹跟踪"
        assert window.waypoints.selected_motion_guard() is MotionGuardMode.MONITOR
        assert window.waypoints.motion_guard_combo.isEnabled()
        assert "仅监测（不干预）" in window.waypoints.parameters_button.toolTip()
        assert window.waypoints.reference_combo.isEnabled()
        assert window.waypoints.tracking_combo.isEnabled()
        assert window.waypoints.strategy_combo.count() == 4
        assert window.waypoints.strategy_combo.itemText(3) == "巡线"
        assert window.waypoints.reference_combo.count() == 4
        assert window.waypoints.tracking_combo.count() == 2
        assert window.waypoints.selected_strategy() is WaypointFlightStrategy.STRAIGHT
        assert (
            window.waypoints.selected_reference_generator()
            is WaypointReferenceGenerator.TRAPEZOIDAL_PROFILE
        )
        assert (
            window.waypoints.selected_tracking_controller()
            is WaypointTrackingController.TRAJECTORY_PD_DOB
        )
        window.waypoints.reference_combo.setCurrentIndex(
            WaypointReferenceGenerator.JERK_LIMITED_S_CURVE.value
        )
        window.waypoints.tracking_combo.setCurrentIndex(
            WaypointTrackingController.TRAJECTORY_PD_DOB.value
        )

        ros.current_snapshot = _operational_snapshot(armed=True)
        window._refresh()
        assert window.waypoints.send_button.isEnabled()
        assert not window.waypoints.strategy_combo.isEnabled()
        assert not window.waypoints.mode_combo.isEnabled()
        assert not window.waypoints.motion_guard_combo.isEnabled()
        assert not window.waypoints.reference_combo.isEnabled()
        assert not window.waypoints.tracking_combo.isEnabled()

    finally:
        _close_window(window)


@pytest.mark.parametrize("strategy", (0, 3))
def test_path_follow_switch_and_reconnect_keep_takeoff_settings(strategy) -> None:
    """直线和巡线可往返切换，重连按起飞锁值恢复，悬停参考不改变上传值。"""
    ready = replace(
        _operational_snapshot(armed=False), path_follow_available=True,
        line_follow_protocol=LINE_FOLLOW_PROTOCOL,
    )
    window, ros = _window(ready)
    try:
        _connect_simulation(window)
        panel = window.waypoints
        panel.add_button.click()
        panel.strategy_combo.setCurrentIndex(strategy)
        guard = panel.motion_guard_combo
        guard.setCurrentIndex(guard.findData(MotionGuardMode.ENFORCE))
        panel.reference_combo.setCurrentIndex(3)
        panel.tracking_combo.setCurrentIndex(0)
        assert panel.mode_combo.model().item(1).isEnabled()
        panel.mode_combo.setCurrentIndex(1)
        assert "路径跟随" in panel.parameters_button.text()
        assert "路径跟随接口已确认" in panel.parameters_button.toolTip()
        assert "避障" not in panel.parameters_button.toolTip()
        assert "沿程速度" in panel.parameters_button.toolTip()
        assert "限 jerk" not in panel.parameters_button.toolTip()
        assert (panel.selected_reference_generator(), panel.selected_tracking_controller()) == (5, 1)
        panel.mode_combo.setCurrentIndex(0)
        assert (panel.selected_reference_generator(), panel.selected_tracking_controller()) == (3, 0)
        assert panel.selected_motion_guard() is MotionGuardMode.ENFORCE
        panel.mode_combo.setCurrentIndex(1)
        window._takeoff()
        assert ros.calls == [("takeoff", (0.3, strategy, 5, 1, 2))]
        assert not panel.mode_combo.isEnabled()
        assert not guard.isEnabled()

        # 模拟另一台地面站以旧的控件初值接入本次飞行。
        panel.mode_combo.setCurrentIndex(0)
        guard.setCurrentIndex(guard.findData(MotionGuardMode.MONITOR))
        ros.current_snapshot = replace(
            _operational_snapshot(armed=True), path_follow_available=True,
            line_follow_protocol=LINE_FOLLOW_PROTOCOL, flight_strategy=strategy,
            waypoint_configuration_locked=True, locked_reference_generator=5,
            locked_tracking_controller=1, locked_motion_guard=2, active_reference_generator=0,
        )
        window._refresh()
        assert panel.mode_combo.currentText() == "路径跟随"
        assert guard.currentText() == "正式启用" and not guard.isEnabled()
        assert not panel.mode_combo.isEnabled()
        assert "已锁定" in panel.parameters_button.toolTip()
        panel.send_button.click()
        assert ros.calls[-1][0] == "waypoints"
        assert ros.calls[-1][1][1:4] == (strategy, 5, 1)
        assert ros.calls[-1][1][5] == 2

        ros.current_snapshot = replace(ros.current_snapshot, locked_reference_generator=2)
        window._refresh()
        assert panel.mode_combo.currentText() == "轨迹跟踪"
        assert (panel.selected_reference_generator(), panel.selected_tracking_controller()) == (2, 1)
    finally:
        _close_window(window)


@pytest.mark.parametrize("guard,braking,recovering", (
    (MotionGuardMode.MONITOR, "达到制动条件", "达到恢复条件"),
    (MotionGuardMode.ENFORCE, "正在制动", "正在恢复"),
))
def test_motion_guard_reports_monitoring_and_intervention_separately(guard, braking, recovering) -> None:
    """相同的机载阶段码分别表示仅触发判据和实际动作，异常在参数折叠时也可见。"""
    locked = replace(
        _operational_snapshot(armed=True), waypoint_configuration_locked=True, locked_motion_guard=guard,
        locked_reference_generator=2, locked_tracking_controller=1,
    )
    window, ros = _window(locked)
    try:
        _connect_simulation(window)
        panel = window.waypoints
        assert not panel.parameters_button.isChecked()
        for state, phase in (
            (MotionGuardState.SUSPECT, "疑似异常"),
            (MotionGuardState.BRAKING, braking),
            (MotionGuardState.RECOVERING, recovering),
        ):
            ros.current_snapshot = replace(locked, motion_guard_state=state.value, motion_guard_detail="定位异常")
            window._refresh()
            for text in (panel.status_label.text(), panel.parameters_button.toolTip()):
                assert guard.description in text and phase in text and "定位异常" in text
                if guard is MotionGuardMode.MONITOR:
                    assert "正在制动" not in text and "正在恢复" not in text
            assert panel.status_label.isVisible() and panel.parameters_button.tone == "warn"
        ros.current_snapshot = replace(locked, motion_guard_state=MotionGuardState.NORMAL)
        window._refresh()
        assert "正常" in panel.motion_guard_summary.text()
        assert panel.status_label.isHidden()
        assert not ros.calls
    finally:
        _close_window(window)


def test_unknown_motion_guard_lock_blocks_only_waypoint_submission() -> None:
    """未知保护模式不得伪装成默认模式，悬停和降落保持可用。"""
    locked = replace(
        _operational_snapshot(armed=True), waypoint_configuration_locked=True,
        locked_reference_generator=2, locked_tracking_controller=1, locked_motion_guard=99,
    )
    window, ros = _window(locked)
    try:
        _connect_simulation(window)
        panel = window.waypoints
        panel.add_button.click()
        window._refresh()
        assert "未知保护模式 99" in panel.status_label.text()
        assert not panel.send_button.isEnabled() and panel.selected_motion_guard() == 99
        assert window.operations.hover_button.isEnabled() and window.operations.land_button.isEnabled()
        ros.current_snapshot = replace(locked, locked_motion_guard=0, motion_guard_state=99)
        window._refresh()
        assert "未知状态 99" in panel.status_label.text()
        assert panel.send_button.isEnabled()
        assert not ros.calls
    finally:
        _close_window(window)


def test_path_follow_rejects_incompatible_reconnection_without_switching_modes() -> None:
    """在线端能力缺失时保留原选择，允许手动改回轨迹跟踪。"""
    ready = replace(_operational_snapshot(armed=False), path_follow_available=True)
    window, ros = _window(ready)
    try:
        _connect_simulation(window)
        panel = window.waypoints
        panel.mode_combo.setCurrentIndex(1)
        ros.current_snapshot = replace(ready, path_follow_available=False)
        window._refresh()
        assert "路径跟随协议不兼容" in panel.status_label.text()
        assert not panel.mode_combo.model().item(1).isEnabled()
        assert panel.selected_reference_generator() == 5
        assert not window.operations.takeoff_button.isEnabled()
        assert window._takeoff() is None
        panel.mode_combo.setCurrentIndex(0)
        assert panel.status_label.isHidden()
        assert window.operations.takeoff_button.isEnabled()
        panel.add_button.click()
        ros.current_snapshot = replace(
            _operational_snapshot(armed=True), waypoint_configuration_locked=True,
            locked_reference_generator=5, locked_tracking_controller=1,
        )
        window._refresh()
        assert panel.selected_reference_generator() == 5
        assert not panel.send_button.isEnabled()
        assert window.operations.hover_button.isEnabled() and window.operations.land_button.isEnabled()
        assert not ros.calls
    finally:
        _close_window(window)


def test_line_follow_requires_protocol_but_not_planner_or_visible_line() -> None:
    """过期协议阻止巡线，视觉不可用则保留全部原直线配置与悬停、降落入口。"""
    window, ros = _window(_operational_snapshot(armed=False))
    try:
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()
        panel = window.waypoints
        panel.add_button.click()
        panel.strategy_combo.setCurrentIndex(1)
        panel.strategy_combo.setCurrentIndex(3)
        for version, protocol in (("3.7", 1), (INTERFACE_VERSION, 0)):
            ros.current_snapshot = replace(
                ros.current_snapshot, interface_version=version, line_follow_protocol=protocol,
            )
            window._refresh()
            assert not window.operations.takeoff_button.isEnabled()
            assert "巡线协议不兼容" in panel.status_label.text()
            assert window._takeoff() is None and not ros.calls
        ros.current_snapshot = replace(ros.current_snapshot, line_follow_protocol=LINE_FOLLOW_PROTOCOL)
        window._refresh()
        assert panel.status_label.isHidden()
        assert "无可靠参考时按直线飞行" in panel.strategy_combo.toolTip()
        ros.current_snapshot = replace(
            ros.current_snapshot, line_follow_protocol=LINE_FOLLOW_PROTOCOL,
            line_follow_detail="下视图像中断，直线跟踪",
        )
        window._refresh()
        assert window.operations.takeoff_button.isEnabled()
        assert panel.reference_combo.isEnabled() and panel.reference_combo.model().item(0).isEnabled()
        assert panel.tracking_combo.isEnabled()
        assert "下视图像中断" in panel.status_label.text()
        assert "规划" not in panel.status_label.text()
        panel.reference_combo.setCurrentIndex(0)
        panel.tracking_combo.setCurrentIndex(0)
        window._takeoff()
        assert ros.calls == [("takeoff", (0.3, 3, 0, 0, 0))]
        ros.current_snapshot = replace(
            ros.current_snapshot, armed=True, active_mode=FlightMode.HOVER,
            flight_strategy=3, waypoint_configuration_locked=True,
        )
        window._refresh()
        assert not panel.strategy_combo.isEnabled()
        assert panel.send_button.isEnabled()
        panel.send_button.click()
        assert ros.calls[-1][0] == "waypoints"
        assert ros.calls[-1][1][1:4] == (3, 0, 0)
        ros.current_snapshot = replace(ros.current_snapshot, line_follow_protocol=0)
        window._refresh()
        assert "巡线协议不兼容" in panel.status_label.text()
        assert window.operations.hover_button.isEnabled() and window.operations.land_button.isEnabled()
    finally:
        _close_window(window)


@pytest.mark.parametrize("strategy", (0, 1, 2))
def test_simulation_upstream_03_keeps_selected_strategy(strategy) -> None:
    """直线无需规划器。两种避障未就绪时拒绝 03，就绪后按原选择起飞和上传。"""
    from ground_station_core.upstream.mapping import parse_command
    from ground_station_core.upstream.models import CommandOrigin

    window, ros = _window(_operational_snapshot(armed=False))
    try:
        window._upstream.connected = True
        _connect_simulation(window)
        window.waypoints.replace_waypoints(((1., 0., .9, 0.),), "仿真巡检")
        window.waypoints.strategy_combo.setCurrentIndex(strategy)
        station = window._upstream.snapshot()
        command = parse_command({"clientNo": station.client_no, "type": 1, "commandNo": "03"}, station.client_no)
        command = replace(command, received_origin=CommandOrigin(station.url, station.client_no, 1))
        if strategy in (1, 2):
            window._handle_upstream_command(command)
            assert not ros.calls and window._upstream_sequence is None
            assert "机载避障尚未就绪" in window.activity_banner.message_label.text()
            assert window.waypoints.selected_strategy() == strategy
            ros.current_snapshot = replace(ros.current_snapshot, avoidance_ready=True)
        window._handle_upstream_command(command)
        assert window.waypoints.selected_strategy() == strategy
        assert ros.calls == [("takeoff", (0.3, strategy, 2, 1, 0))]
        assert window._upstream_sequence.plan.strategy == strategy
        ros.current_snapshot = replace(
            _operational_snapshot(armed=True), waypoint_configuration_locked=True,
            avoidance_ready=ros.current_snapshot.avoidance_ready,
            flight_strategy=strategy, locked_reference_generator=2, locked_tracking_controller=1,
        )
        ros.results.append(CommandResult(1, 1, "takeoff", True, "起飞完成"))
        window._refresh()
        assert ros.calls[-1][0] == "waypoints" and ros.calls[-1][1][1:4] == (strategy, 2, 1)
        assert window.waypoints.selected_strategy() == strategy
    finally:
        _close_window(window)


@pytest.mark.parametrize("strategy", (1, 2))
def test_simulation_return_preserves_locked_avoidance_strategy(strategy) -> None:
    """返航也须遵守当前机载锁定策略，规划器缺失时保留人工接管入口。"""
    snapshot = replace(
        _operational_snapshot(armed=True), waypoint_configuration_locked=True,
        flight_strategy=strategy, locked_reference_generator=2, locked_tracking_controller=1,
    )
    window, ros = _window(snapshot)
    try:
        window._upstream.connected = True
        _connect_simulation(window)
        assert not window._start_return_sequence("return", snapshot)
        assert not ros.calls and window._upstream_sequence is None
        assert window.waypoints.selected_strategy() == strategy
        assert window.operations.hover_button.isEnabled() and window.operations.land_button.isEnabled()

        ros.current_snapshot = replace(snapshot, avoidance_ready=True)
        window._refresh()
        assert window._start_return_sequence("return", ros.current_snapshot)
        assert window._upstream_sequence.plan.strategy == strategy
        assert ros.calls[-1][0] == "waypoints" and ros.calls[-1][1][1:4] == (strategy, 2, 1)
        assert ("mission", (1, "return", (1,))) in window._upstream.calls
    finally:
        _close_window(window)


def test_motion_guard_change_during_inspection_admission_cancels_takeoff() -> None:
    """执行副本已冻结后即使程序改写了控件，也不能按意外保护设置起飞。"""
    window, ros = _window(_operational_snapshot(armed=False))
    try:
        _connect_simulation(window)
        panel = window.waypoints
        panel.add_button.click()
        original = window._lock_waypoint_editor

        def change_guard():
            original()
            combo = panel.motion_guard_combo
            combo.setCurrentIndex(combo.findData(MotionGuardMode.ENFORCE))

        window._lock_waypoint_editor = change_guard
        window._handle_upstream_command(_inspection_command("03"))
        assert not ros.calls and window._upstream_sequence is None
        assert any("巡检航点配置已改变" in event.message for event in window._events.snapshot())
    finally:
        _close_window(window)


@pytest.mark.parametrize("generator", (2, 5))
def test_upstream_line_follow_preserves_selection_and_recovers_armed_lock(generator) -> None:
    """仿真 03 不得静默重置巡线，重连时按锁值而非悬停中的当前参考上传。"""
    from ground_station_core.upstream.mapping import parse_command

    window, ros = _window(replace(_operational_snapshot(armed=False), path_follow_available=True))
    try:
        _connect_simulation(window)
        panel = window.waypoints
        point = Waypoint(1.0, 0.0, 0.9, 0.0, True, True, 7, False)
        panel.replace_waypoints((point,), "巡线校准")
        panel.strategy_combo.setCurrentIndex(3)
        guard = panel.motion_guard_combo
        guard.setCurrentIndex(guard.findData(MotionGuardMode.OFF))
        if generator == 5:
            panel.mode_combo.setCurrentIndex(1)
        command = parse_command({"clientNo": "UAV01001", "type": 1, "commandNo": "03"}, "UAV01001")
        window._handle_upstream_command(command)
        assert not ros.calls and window._upstream_sequence is None
        assert panel.selected_strategy() == 3 and "巡线协议不兼容" in panel.status_label.text()
        ros.current_snapshot = replace(ros.current_snapshot, line_follow_protocol=LINE_FOLLOW_PROTOCOL)
        window._handle_upstream_command(command)
        assert ros.calls[-1] == ("takeoff", (0.3, 3, generator, 1, 1))
        assert window._upstream_sequence.plan.motion_guard is MotionGuardMode.OFF
        # 重连时各控件可能仍是启动时或断线前的值。
        panel.strategy_combo.setCurrentIndex(0)
        panel.mode_combo.setCurrentIndex(0)
        panel.reference_combo.setCurrentIndex(0)
        guard.setCurrentIndex(guard.findData(MotionGuardMode.MONITOR))
        ros.current_snapshot = replace(
            _operational_snapshot(armed=True), line_follow_protocol=LINE_FOLLOW_PROTOCOL, path_follow_available=True,
            flight_strategy=3, waypoint_configuration_locked=True,
            locked_reference_generator=generator, locked_tracking_controller=1, locked_motion_guard=1,
        )
        ros.results.append(CommandResult(1, 1, "takeoff", True, "起飞完成"))
        window._refresh()
        assert panel.selected_strategy() == 3 and panel.selected_reference_generator() == generator
        assert not panel.strategy_combo.isEnabled()
        assert ros.calls[-1][0] == "waypoints"
        assert ros.calls[-1][1][:4] == ((point,), 3, generator, 1)
        assert ros.calls[-1][1][5] == 1
    finally:
        _close_window(window)


def test_waypoint_simulation_and_hardware_confirmation() -> None:
    """仿真有效组合免确认；实机任务只有用户确认后才发送。"""
    from ground_station_core.models import (
        WaypointFlightStrategy, WaypointReferenceGenerator, WaypointTrackingController,
    )

    window, ros = _window(_operational_snapshot(armed=False))
    try:
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()
        window.waypoints.add_button.click()
        window.waypoints.x_input.setValue(2.)
        window.waypoints.add_button.click()
        ros.current_snapshot = _operational_snapshot(armed=True)
        window._refresh()
        window._confirm_action = lambda *_args, **_kwargs: (_ for _ in ()).throw(
            AssertionError("仿真航点发送不得弹出二次确认")
        )
        window._send_waypoints(window.waypoints.waypoints)
        assert len(ros.calls) == 1
        assert ros.calls[-1][0] == "waypoints"

        assert window._task.interrupt_waypoints(window._active_waypoint_ticket)
        ros.current_snapshot = _operational_snapshot(armed=False)
        window._connection_mode = "hardware"
        window._refresh()
        window.waypoints.strategy_combo.setCurrentIndex(1)  # 自动避障锁定规划轨迹。
        ros.current_snapshot = replace(_operational_snapshot(armed=True), avoidance_ready=True)
        window._refresh()
        window._confirm_action = lambda *_args, **_kwargs: False
        window._send_waypoints(
            window.waypoints.waypoints, window.waypoints.selected_strategy()
        )
        assert len(ros.calls) == 1
        window._confirm_action = lambda *_args, **_kwargs: True
        window._send_waypoints(
            window.waypoints.waypoints, window.waypoints.selected_strategy()
        )
        assert len(ros.calls) == 2
        assert ros.calls[-1][0] == "waypoints"
        (
            waypoints_arg,
            strategy_arg,
            generator_arg,
            controller_arg,
            photo_nos_arg,
            guard_arg,
        ) = ros.calls[-1][1]
        assert len(waypoints_arg) == 2
        # 规划轨迹实际由机载回读 4；输入保留 2 用于 yaw 参考管理。
        assert strategy_arg is WaypointFlightStrategy.AVOID
        assert generator_arg is WaypointReferenceGenerator.TRAPEZOIDAL_PROFILE
        assert controller_arg is WaypointTrackingController.TRAJECTORY_PD_DOB
        assert photo_nos_arg == ()
        assert guard_arg == MotionGuardMode.MONITOR

    finally:
        _close_window(window)


def test_waypoint_responsive_two_column_splitters() -> None:
    """两种窗口尺寸均保留操作、航点和日志区域的可见空间。"""
    window, _ros = _window(_operational_snapshot(armed=False))
    try:
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()
        _application().processEvents()
        left, right = window.workspace_splitter.sizes()
        assert .54 < left / (left + right) < .56
        assert window.height() >= 1000
        actions = window.operations.action_card.layout()
        assert window.manual_button.isVisible()
        assert [actions.itemAt(i).widget().text().split()[0] for i in range(actions.count())] == [
            "起飞", "制动", "手动", "降落"
        ]
        assert window.workspace.splitter.y() == 0
        assert window.log_panel.isVisible() and window.show_log_action.isChecked()
        window._reset_layout()
        for width, height in ((1180, 700), (1800, 1000)):
            window.resize(width, height)
            from tests.support.qt import _wait_for
            _wait_for(lambda: window.width() == width and window.height() == height)
            _application().processEvents()
            assert window.size().width() == width
            assert window.size().height() == height
            assert window.operations.isVisible()
            assert window.preview.isVisible()
            assert window.waypoints.isVisible()
            assert window.log_panel.isVisible()
            assert window.workspace_splitter.count() == 2
            assert window.operations.width() >= 650
            window.manual_button.click()
            assert window.operations.manual_panel.isVisible()
            assert window.manual_button.isChecked()
            assert window.operations.hover_button.isVisible()
            assert window.operations.land_button.isVisible()
            window.manual_button.click()
            assert window.waypoints.width() > 380
            assert window.log_panel.height() >= window.log_panel.minimumHeight()
    finally:
        _close_window(window)


def test_unverified_generator_controller_pair_requires_explicit_confirmation() -> None:
    """自由组合保持可用，但不推荐搭配在仿真中也必须默认取消告警。"""
    from ground_station_core.models import (
        WaypointReferenceGenerator,
        WaypointTrackingController,
    )

    window, ros = _window(_operational_snapshot(armed=False))
    try:
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()
        window.waypoints.add_button.click()
        window.waypoints.reference_combo.setCurrentIndex(
            WaypointReferenceGenerator.JERK_LIMITED_S_CURVE.value
        )
        window.waypoints.tracking_combo.setCurrentIndex(
            WaypointTrackingController.POSITION_PD_DOB.value
        )
        ros.current_snapshot = _operational_snapshot(armed=True)
        window._refresh()

        confirmations: list[tuple[str, str]] = []
        approve = [False]

        def confirm(title: str, message: str, **_kwargs) -> bool:
            confirmations.append((title, message))
            return approve[0]

        window._confirm_action = confirm
        window._send_waypoints(window.waypoints.waypoints)
        assert not ros.calls
        assert confirmations[-1][0] == "实验组合警告"
        assert "不是已验证搭配" in confirmations[-1][1]

        approve[0] = True
        window._send_waypoints(window.waypoints.waypoints)
        assert ros.calls[-1][0] == "waypoints"
    finally:
        _close_window(window)


def test_waypoint_preview_tracks_edits_and_clear_without_upload(tmp_path) -> None:
    """内置画布只跟随当前草稿，增删点不启动外部预览或提交任务。"""
    environment = _FakeEnvironment()
    window, ros = _window(
        _operational_snapshot(armed=False), environment=environment, factory=_window_factory(tmp_path),
    )
    try:
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()
        panel = window.waypoints
        canvas = window.preview.canvas
        assert not canvas.points
        panel.x_input.setValue(1.0)
        panel.y_input.setValue(-2.0)
        panel.z_input.setValue(3.0)
        panel.yaw_input.setValue(90.0)
        panel.add_button.click()
        assert canvas.points == panel.waypoints == (Waypoint(1., -2., 3., math.pi / 2),)

        panel.x_input.setValue(4.0)
        panel.add_button.click()
        assert canvas.points == panel.waypoints and [p.x for p in canvas.points] == [1., 4.]
        panel.clear_waypoints()
        assert canvas.points == panel.waypoints == ()
        assert window.preview._scene._subscriber is None and not ros.calls
    finally:
        _close_window(window)


def test_waypoint_cells_update_immediately_and_refresh_active_preview() -> None:
    """真实键入中间航点四项，验证即时预览、精度保留与任务编辑锁。"""
    from tests.support.qt import _wait_for

    environment = _FakeEnvironment()
    window, ros = _window(_operational_snapshot(armed=False), environment=environment)
    original = (
        (1.234567, -2.345678, 3.456789, 0.123456),
        (4.567891, -5.678912, 6.789123, -0.234567),
        (7.891234, -8.912345, 9.123456, 0.345678),
    )
    try:
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()
        panel = window.waypoints
        panel.replace_waypoints(original, "测试")
        window._refresh()
        assert not hasattr(panel, "preview_button")
        assert window.preview.canvas.points == panel.waypoints
        assert not panel.table.item(1, 0).flags() & Qt.ItemFlag.ItemIsEditable

        # 打开再退出未修改的单元格，不能把采点/导入的原始精度截断。
        item = panel.table.item(1, 1)
        panel.table.setCurrentItem(item)
        panel.table.editItem(item)
        _application().processEvents()
        editor = panel.table.viewport().findChild(NoWheelDoubleSpinBox)
        assert editor is not None
        QTest.keyClick(editor, Qt.Key.Key_Return)
        _application().processEvents()
        assert panel.waypoints == tuple(Waypoint(*point) for point in original)
        assert not ros.calls

        for column, text in ((1, "-12.34"), (2, "23.45"), (3, "-0.75"), (4, "-45.6")):
            item = panel.table.item(1, column)
            window.activateWindow()
            panel.table.setFocus()
            panel.table.setCurrentItem(item)
            panel.table.editItem(item)
            _application().processEvents()
            _wait_for(lambda: any(control.isVisible() for control in panel.table.viewport().findChildren(NoWheelDoubleSpinBox)))
            editor = next(
                control for control in panel.table.viewport().findChildren(NoWheelDoubleSpinBox)
                if control.isVisible()
            )
            source = (panel.x_input, panel.y_input, panel.z_input, panel.yaw_input)[column - 1]
            assert (editor.minimum(), editor.maximum()) == (source.minimum(), source.maximum())
            assert editor.geometry() == panel.table.visualItemRect(item)
            # 真实桌面先确认编辑器取得焦点，再验证刷新不会夺走焦点。
            window.activateWindow()
            editor.setFocus()
            _wait_for(editor.hasFocus)
            editor.lineEdit().selectAll()
            QTest.keyClicks(editor.lineEdit(), text)
            value = math.radians(float(text)) if column == 4 else float(text)
            # 不失焦、不按回车、不点确认时，内部列表与预览已更新。
            assert math.isclose(panel.waypoints[1][column - 1], value)
            assert panel.waypoints[0] == Waypoint(*original[0])
            assert panel.waypoints[2] == Waypoint(*original[2])
            assert window.preview.canvas.points == panel.waypoints
            assert editor.lineEdit().text() == text
            window._refresh()
            assert editor.hasFocus()
            QTest.keyClick(editor, Qt.Key.Key_Escape)
            _wait_for(lambda: not any(control.isVisible() for control in panel.table.viewport().findChildren(NoWheelDoubleSpinBox)))
            _application().processEvents()
            assert item.text() == (f"{float(text):+.1f}" if column == 4 else f"{float(text):+.2f}")

        assert window.preview._scene._subscriber is None
        assert not any(call[0] in ("waypoints", "waypoint_preview") for call in ros.calls)
        edited = panel.waypoints
        panel.table.selectRow(1)
        panel.up_button.click()
        assert panel.waypoints == (edited[1], edited[0], edited[2])
        assert window.preview.canvas.points == panel.waypoints

        window._task.queued("waypoints")
        window._task.discard("waypoints")
        window._refresh()
        assert panel.table.isEnabled() and not panel.table.item(0, 1).flags() & Qt.ItemFlag.ItemIsEditable
        assert not panel.up_button.isEnabled()
    finally:
        _close_window(window)


def test_waypoint_editor_actions_units_and_strategy_popup_remain_usable() -> None:
    """航点编辑保留单位、可识别操作及完整可用的策略菜单，不冻结像素布局。"""
    window, _ros = _window(_operational_snapshot(armed=False))
    try:
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()
        panel = window.waypoints
        assert [
            panel.x_input.suffix(),
            panel.y_input.suffix(),
            panel.z_input.suffix(),
            panel.yaw_input.suffix(),
        ] == ["m", "m", "m", "°"]
        assert "单位" in panel.x_input.toolTip()
        panel.add_button.click()
        panel.x_input.setValue(2.0)
        panel.add_button.click()
        assert len(panel.waypoints) == 2
        assert panel.table.alternatingRowColors()
        assert panel.source_label.isHidden() and not panel.source_label.text()
        for button in (panel.add_button, panel.up_button, panel.down_button,
                       panel.remove_button, panel.clear_button,
                       panel.import_button, panel.export_button, panel.send_button):
            assert button.isVisible() and not button.visibleRegion().isEmpty()
            assert button.text() or not button.icon().isNull()
            assert button.text() or button.accessibleName()
        assert "删除" in panel.remove_button.accessibleName()
        assert window.preview.fit_button.isEnabled()
        assert "CSV" in panel.import_button.toolTip()
        assert "CSV" in panel.export_button.toolTip()
        assert not panel.parentWidget().isWindow()
        assert panel.strategy_combo.isVisible() and not panel.strategy_combo.visibleRegion().isEmpty()
        assert panel.reference_combo.count() == 4
        assert panel.tracking_combo.count() == 2
        # 状态行平时隐藏，校准及命令结果可在执行卡内展开。
        assert not panel.status_label.isVisible()
        assert panel.status_label.parentWidget() is not None
        assert (
            panel.status_label.parentWidget().content_layout.indexOf(panel.status_label)
            >= 0
        )
        panel.set_result("航点状态回归", running=False)
        assert panel.status_label.text() == "航点状态回归"
        assert panel.status_label.isVisible()

        panel.parameters_button.setChecked(True)
        _application().processEvents()
        combo = panel.strategy_combo
        combo.showPopup()
        _application().processEvents()
        popup = combo.popup_menu
        combo_bottom = combo.mapToGlobal(QPoint(0, combo.height())).y()
        assert popup.frameGeometry().top() >= combo_bottom
        actions = popup.actions()
        assert len(actions) == combo.count() == 4
        assert [action.text() for action in actions] == [
            combo.itemText(index) for index in range(combo.count())
        ]
        assert all(popup.actionGeometry(action).height() > 0 for action in actions)
        assert all(popup.rect().contains(popup.actionGeometry(action)) for action in actions)
        actions[1].trigger()
        _application().processEvents()
        assert combo.currentIndex() == 1
        assert not popup.isVisible()

        panel._progress_tracking = True
        window._task.queued("waypoints")
        window._task.discard("waypoints")
        window._refresh()
        assert not panel.add_button.isEnabled()
        assert not panel.import_button.isEnabled()
        assert panel.export_button.isEnabled()
        assert window.preview.fit_button.isEnabled()
        assert not panel.strategy_combo.isEnabled()
        assert all(
            not control.isEnabled()
            for control in (
                panel.x_input,
                panel.y_input,
                panel.z_input,
                panel.yaw_input,
            )
        )
    finally:
        _close_window(window)


def test_waypoint_file_button_and_table_drop_replace_only_after_confirmation(
    tmp_path: Path,
) -> None:
    """按钮和真实表格拖放共用解析/确认链，取消不变、确认后按行替换。"""
    window, _ros = _window(_operational_snapshot(armed=True))
    try:
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()
        panel = window.waypoints
        panel.x_input.setValue(9.0)
        panel.add_button.click()
        original = panel.waypoints

        selected = tmp_path / "selected.csv"
        selected.write_text(
            "index,x,y,z,yaw\n1,1.25,-2.5,3.0,90\n2,4.0,5.0,6.0,-180\n",
            encoding="utf-8",
        )
        confirmations: list[tuple[str, str]] = []
        approve = [False]

        def confirm(title: str, message: str, **_kwargs) -> bool:
            confirmations.append((title, message))
            return approve[0]

        window._confirm_action = confirm
        with patch(
            "ground_station_core.qt_ui.main_window.QFileDialog.getOpenFileName",
            return_value=(str(selected), "CSV 文件 (*.csv)"),
        ) as chooser:
            panel.import_button.click()
        chooser.assert_called_once()
        chooser_arguments = chooser.call_args.args
        assert Path(chooser_arguments[2]) == PROJECT_ROOT / "examples"
        assert "*.csv" in chooser_arguments[3]
        assert panel.waypoints == tuple(Waypoint(*point) for point in original)
        assert confirmations[-1][0] == "从文件导入航点"
        assert "清空并替换当前列表中的 1 个航点" in confirmations[-1][1]
        assert "绝对本地 ENU" in confirmations[-1][1]

        approve[0] = True
        with patch(
            "ground_station_core.qt_ui.main_window.QFileDialog.getOpenFileName",
            return_value=(str(selected), "CSV 文件 (*.csv)"),
        ):
            panel.import_button.click()
        assert len(panel.waypoints) == panel.table.rowCount() == 2
        assert panel.waypoints[0][:3] == (1.25, -2.5, 3.0)
        assert math.isclose(panel.waypoints[0][3], math.pi / 2.0)
        assert math.isclose(panel.waypoints[1][3], -math.pi)
        assert panel.table.item(0, 0).text() == "1"
        assert panel.table.item(0, 1).text() == "+1.25"
        assert panel.progress_summary == "尚未执行"

        dropped = tmp_path / "dropped.csv"
        dropped.write_text(
            "index,x,y,z,yaw\n1,-3.0,7.5,2.0,45\n",
            encoding="utf-8",
        )
        mime_data = QMimeData()
        mime_data.setUrls([QUrl.fromLocalFile(str(dropped))])
        drag_event = QDragEnterEvent(
            QPoint(10, 10),
            Qt.DropAction.CopyAction,
            mime_data,
            Qt.MouseButton.LeftButton,
            Qt.KeyboardModifier.NoModifier,
        )
        panel.table.dragEnterEvent(drag_event)
        assert drag_event.isAccepted()
        drop_event = QDropEvent(
            QPointF(10.0, 10.0),
            Qt.DropAction.CopyAction,
            mime_data,
            Qt.MouseButton.LeftButton,
            Qt.KeyboardModifier.NoModifier,
        )
        panel.table.dropEvent(drop_event)
        assert drop_event.isAccepted()
        assert len(confirmations) == 3
        assert panel.waypoints[0][:3] == (-3.0, 7.5, 2.0)
        assert math.isclose(panel.waypoints[0][3], math.pi / 4.0)
        assert any(
            event.source == "waypoint-import" and event.level is LogLevel.INFO
            for event in window.event_log.snapshot()
        )
    finally:
        _close_window(window)


def test_waypoint_export_button_saves_only_current_gui_list_as_csv(
    tmp_path: Path,
) -> None:
    """非空列表启用导出，保存器默认项目 export 目录且不访问机载任务。"""
    window, ros = _window(_operational_snapshot(armed=True))
    try:
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()
        panel = window.waypoints
        assert not panel.export_button.isEnabled()

        panel.x_input.setValue(1.25)
        panel.y_input.setValue(-2.5)
        panel.z_input.setValue(3.0)
        panel.yaw_input.setValue(90.0)
        panel.add_button.click()
        assert panel.export_button.isEnabled()

        destination_without_suffix = tmp_path / "chosen-waypoints"
        with patch(
            "ground_station_core.qt_ui.main_window.QFileDialog.getSaveFileName",
            return_value=(str(destination_without_suffix), "CSV 文件 (*.csv)"),
        ) as chooser:
            panel.export_button.click()

        chooser.assert_called_once()
        chooser_arguments = chooser.call_args.args
        default_path = Path(chooser_arguments[2])
        assert default_path.parent == PROJECT_ROOT / "export"
        assert default_path.name.startswith("waypoints-export-")
        assert default_path.suffix == ".csv"
        assert chooser_arguments[3] == "CSV 文件 (*.csv)"
        assert (tmp_path / "chosen-waypoints.csv").read_text(
            encoding="utf-8"
        ).splitlines() == [
            "index,x,y,z,yaw,is_inspection,is_calibration,calibration_tag_id,continue_window",
            "1,1.25,-2.5,3,90,false,false,0,false",
        ]
        assert not any(call[0] in ("waypoints", "waypoint_preview") for call in ros.calls)
        assert any(
            event.source == "waypoint-export" and event.level is LogLevel.INFO
            for event in window.event_log.snapshot()
        )
    finally:
        _close_window(window)


@pytest.fixture
def export_window(tmp_path, monkeypatch):
    """固定临时保存目录，导出只读当前航线，不接触任何现场文件。"""
    monkeypatch.setattr(main_window, "PROJECT_ROOT", tmp_path)
    window, ros = _window(_operational_snapshot(armed=False), factory=_window_factory(tmp_path))
    try:
        window._timer.stop()
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()
        yield window, ros
    finally:
        _close_window(window)


@pytest.mark.parametrize("suffix", ["", ".csv"])
def test_export_confirms_actual_csv_before_replacing(export_window, tmp_path, suffix):
    """取消或拒绝覆盖应保留原文件，只在确认最终 CSV 路径后写入。"""
    window, ros = export_window
    panel = window.waypoints
    panel.add_button.click()
    calls = list(ros.calls)
    destination = tmp_path / "chosen.csv"
    destination.write_bytes(b"old")
    choice = (str(tmp_path / f"chosen{suffix}"), "CSV 文件 (*.csv)")
    new_file = (str(tmp_path / f"new{suffix}"), "CSV 文件 (*.csv)")
    with (
        patch.object(
            main_window.QFileDialog, "getSaveFileName",
            side_effect=[("", ""), new_file, choice, choice],
        ) as choose,
        patch.object(window, "_confirm_action", side_effect=[False, True]) as confirm,
    ):
        panel.export_button.click()
        assert not (tmp_path / "new.csv").exists()
        panel.export_button.click()
        assert load_route_file(tmp_path / "new.csv").waypoints == panel.waypoints
        confirm.assert_not_called()
        assert destination.read_bytes() == b"old"
        panel.export_button.click()
        assert destination.read_bytes() == b"old"
        panel.export_button.click()
    assert choose.call_args.kwargs["options"] & main_window.QFileDialog.Option.DontConfirmOverwrite
    assert confirm.call_count == 2
    assert all(str(destination) in call.args[1] for call in confirm.call_args_list)
    assert load_route_file(destination).waypoints == panel.waypoints
    assert not (tmp_path / "chosen").exists()
    assert ros.calls == calls


def test_close_overwrite_dialog_then_retry_keeps_route_tags(export_window, tmp_path, monkeypatch):
    """真实关闭覆盖确认等同取消，下一次明确同意才能替换文件及其 Tag 表。"""
    window, ros = export_window
    destination = tmp_path / "route.csv"
    destination.write_bytes(b"previous")
    panel = window.waypoints
    panel.replace_waypoints(
        (Waypoint(1., 2., 1., 0., True, True, 7),), "CSV",
        tags={7: RouteTag(1., 2., 0., 45., .15)},
    )
    original = panel.route
    dialogs = []
    message_box = window._message_box

    def arrange_response(*args, **kwargs):
        dialog = message_box(*args, **kwargs)
        dialogs.append(dialog)
        answer = dialog.close if len(dialogs) == 1 else dialog.button(QMessageBox.StandardButton.Yes).click
        QTimer.singleShot(0, answer)
        return dialog

    monkeypatch.setattr(window, "_message_box", arrange_response)
    with (
        patch.object(main_window.QFileDialog, "getSaveFileName", return_value=(str(destination), "")),
        patch.object(window, "_show_waypoint_export_error") as error,
    ):
        panel.export_button.click()
        assert destination.read_bytes() == b"previous"
        assert dialogs[0].defaultButton() == dialogs[0].button(QMessageBox.StandardButton.Cancel)
        panel.export_button.click()
    error.assert_not_called()
    assert len(dialogs) == 2
    assert load_route_file(destination) == original == panel.route
    assert not ros.calls


def test_invalid_or_multiple_dropped_files_preserve_existing_waypoints(
    tmp_path: Path,
) -> None:
    """拖入错误格式或多个文件会明确告警，且不会部分清空当前列表。"""
    window, _ros = _window(_operational_snapshot(armed=True))
    try:
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()
        window.waypoints.add_button.click()
        original = window.waypoints.waypoints
        invalid = tmp_path / "invalid.csv"
        invalid.write_text("index,x,y,z,yaw\n1,not-a-number,0,1,0\n", encoding="utf-8")
        second = tmp_path / "second.csv"
        second.write_text("index,x,y,z,yaw\n1,0,0,1,0\n", encoding="utf-8")
        notices: list[tuple[str, str]] = []
        window._show_notice = lambda title, message, _icon: notices.append(
            (title, message)
        )
        window._confirm_action = lambda *_args, **_kwargs: (_ for _ in ()).throw(
            AssertionError("无效或多文件导入不得进入替换确认")
        )

        window.waypoints.files_dropped.emit((str(invalid),))
        assert window.waypoints.waypoints == tuple(Waypoint(*point) for point in original)
        assert notices[-1][0] == "航点导入失败"
        assert "不是有效数字" in notices[-1][1]

        window.waypoints.files_dropped.emit((str(invalid), str(second)))
        assert window.waypoints.waypoints == tuple(Waypoint(*point) for point in original)
        assert "一次只能导入一个" in notices[-1][1]
    finally:
        _close_window(window)


def test_clearing_completed_waypoints_resets_stale_onboard_progress() -> None:
    """清空本地列表后，机载旧快照不能把已结束任务进度重新显示出来。"""
    window, ros = _window(_operational_snapshot(armed=True))
    try:
        window.waypoints.add_button.click()
        window.waypoints.set_result("任务执行中", running=True)
        stale_snapshot = replace(
            ros.current_snapshot, waypoint_count=1, waypoint_index=1
        )
        window.waypoints.complete_progress(1, 1)
        window.waypoints.update_progress(stale_snapshot)
        assert window.waypoints.completed_count == 1
        assert "1/1" in window.waypoints.progress_summary

        window.waypoints.clear_waypoints()
        window.waypoints.update_progress(stale_snapshot)
        assert window.waypoints.completed_count == 0
        assert not window.waypoints._submitted_count
        assert window.waypoints.progress_summary == "尚未执行"
    finally:
        _close_window(window)


def test_running_waypoint_result_does_not_reset_existing_progress() -> None:
    """后续 RUNNING 结果不得把已完成航点进度闪回“等待机载任务进度”。"""
    window, ros = _window(_operational_snapshot(armed=True))
    try:
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()
        window.waypoints.add_button.click()
        window.waypoints.x_input.setValue(2.0)
        window.waypoints.add_button.click()
        window._refresh()
        window.waypoints.queue_progress(7, 2)
        window.waypoints.set_result("任务执行中", running=True)
        progressed = replace(ros.current_snapshot, active_mode=FlightMode.WAYPOINT,
                             active_command_sequence=7, waypoint_count=2, waypoint_index=1)
        window.waypoints.update_progress(progressed)
        before = (
            window.waypoints.completed_count,
            window.waypoints._submitted_count,
            window.waypoints.progress_summary,
        )

        window.waypoints.set_result("前往航点 2/2", running=True)
        assert (
            window.waypoints.completed_count,
            window.waypoints._submitted_count,
            window.waypoints.progress_summary,
        ) == before
        assert "等待" not in window.waypoints.progress_summary

        # 只有真正发送下一项新任务时，才允许显式回到新的等待状态。
        window.waypoints.set_result("上一任务完成", running=False)
        window._send_waypoints(window.waypoints.waypoints)
        assert window.waypoints.completed_count == 0
        assert window.waypoints.progress_summary == "等待机载任务进度…"
    finally:
        _close_window(window)


def test_table_distinguishes_selection_target_calibration_and_completion() -> None:
    """同一航线切换阶段时，选中行独立于目标，无实时目标时不再呼吸。"""
    window, ros = _window(_operational_snapshot(armed=True))
    try:
        window.resize(1600, 1020)
        _connect_simulation(window)
        panel, banner = window.waypoints, window.activity_banner
        table = panel.table
        points = tuple(Waypoint(i, 0, 1, 0, True, i < 4, i) for i in range(6))
        panel.replace_waypoints(points, "测试")
        window._refresh()
        ticket = window._send_waypoints(points)
        assert ticket is not None and not panel.findChildren(QProgressBar)
        flying = replace(ros.current_snapshot, active_mode=FlightMode.WAYPOINT,
                         active_command_source_id=ros.source_id, active_command_lease_generation=ros.lease_generation,
                         active_command_sequence=ticket, waypoint_count=6, waypoint_index=4)
        ros.current_snapshot = flying
        window._refresh()
        _application().processEvents()
        table.selectRow(1)
        assert table.row_status(1) == "已完成" and table.row_status(4) == "待执行"
        assert table.row_status(3) == "前往中" and table._pulse.isActive()
        assert window.preview.canvas.current == 3 and window.preview.canvas.selected == 1
        banner.set_message("普通消息", LogLevel.INFO)
        window._refresh()
        assert banner.message_label.text() == "正在前往航点 4 / 6"
        window.manual_button.click()
        assert not table._pulse.isActive()
        window.manual_button.click()
        assert table._pulse.isActive()

        ros.current_snapshot = replace(flying, calibration_active=True)
        window._refresh()
        assert table.row_status(3) == "校准中" and not table._pulse.isActive()
        assert banner.message_label.text() == "航点 4 / 6 · Tag 3"
        ros.current_snapshot = replace(flying, connected=False, waypoint_index=6)
        window._refresh()
        assert "连接中断" in window.readiness.text() and window.preview.canvas.current == -1
        assert table.row_status(3) == "未确认" and table.completed_count == 3
        assert not table._pulse.isActive()
        ros.current_snapshot = flying
        window._refresh()
        table.selectRow(3)
        ros.current_snapshot = _operational_snapshot(armed=True)
        ros.results.append(CommandResult(1, ticket, "waypoints", True, "航点任务完成", True, 6, 6))
        window._refresh()
        assert table.currentRow() == 3 and not table._pulse.isActive()
        assert all(table.row_status(i) == "已完成" for i in range(6))
        assert banner.message_label.text() == "航点任务完成"
        banner._expiry.timeout.emit()
        assert not banner.message_label.text() and "悬停" in window.readiness.text()
    finally:
        _close_window(window)


def test_waypoint_progress_counts_reached_points_not_current_target() -> None:
    """当前目标仍在执行，只有可靠且点数匹配的终态能确认末点。"""
    window, ros = _window(_operational_snapshot(armed=True))
    try:
        window.waypoints.queue_progress(7, 2)
        to_first = replace(
            ros.current_snapshot,
            active_mode=FlightMode.WAYPOINT,
            active_command_sequence=7,
            waypoint_count=2,
            waypoint_index=1,
        )
        window.waypoints.update_progress(to_first)
        assert window.waypoints.completed_count == 0
        assert window.waypoints.progress_summary == "已完成 0/2"

        to_second = replace(to_first, waypoint_index=2)
        window.waypoints.update_progress(to_second)
        assert window.waypoints.completed_count == 1
        assert window.waypoints.progress_summary == "已完成 1/2"

        complete = replace(to_second, active_mode=FlightMode.HOVER)
        window.waypoints.update_progress(complete)
        assert window.waypoints.completed_count == 1
        window.waypoints.complete_progress(3, 3)
        assert window.waypoints.completed_count == 1 and "未确认" in window.waypoints.progress_summary
        window.waypoints.complete_progress(2, 2)
        window.waypoints.update_progress(complete)
        assert window.waypoints.completed_count == 2
        assert window.waypoints.progress_summary == "已完成 2/2"
    finally:
        _close_window(window)


def test_waypoint_terminal_result_fills_progress_when_land_hides_hover_status() -> None:
    """巡检终态紧接 LAND 时，必须用可靠结果补齐最后一格。"""
    window, ros = _window(_operational_snapshot(armed=True))
    try:
        window.waypoints.replace_waypoints(
            (
                (1.0, 0.0, 1.0, 0.0),
                (2.0, 0.0, 1.0, 0.0),
            ),
            "竞态测试",
        )
        window.waypoints.queue_progress(7, 2)
        window._task.queued("waypoints")
        window._task.bind_waypoints(7)

        # GUI 最后看到的 WAYPOINT 帧仍指向末点，因此是 1/2。
        to_last = replace(
            ros.current_snapshot,
            active_mode=FlightMode.WAYPOINT,
            active_command_sequence=7,
            waypoint_index=2,
            waypoint_count=2,
        )
        window.waypoints.update_progress(to_last)
        assert window.waypoints.completed_count == 1

        # 完成后立即降落会清空 ControlStatus 的航点字段；中间
        # HOVER 2/2 帧可能未被 GUI 采到，但可靠终态仍带 2/2。
        ros.current_snapshot = replace(
            to_last,
            active_mode=FlightMode.LAND,
            waypoint_index=0,
            waypoint_count=0,
        )
        ros.results.append(
            CommandResult(
                1,
                7,
                "waypoints",
                True,
                "航点任务完成",
                True,
                waypoint_index=2,
                waypoint_count=2,
            )
        )
        window._refresh()

        assert window.waypoints.completed_count == 2
        assert window.waypoints._submitted_count == 2
        assert window.waypoints.progress_summary == "已完成 2/2"
        assert "航点任务完成" in window.waypoints.execution_card.toolTip()
        assert window.waypoints.status_label.isHidden()

        # 已消费终态的重复/迟到结果不再属于当前 ticket，不能在操作者
        # 清空显示后把旧任务重新补满。
        window.waypoints.reset_progress()
        ros.results.append(
            CommandResult(
                2,
                7,
                "waypoints",
                True,
                "重复的航点任务完成",
                True,
                waypoint_index=2,
                waypoint_count=2,
            )
        )
        window._refresh()
        assert window.waypoints.completed_count == 0
        assert window.waypoints.progress_summary == "尚未执行"
    finally:
        _close_window(window)


def test_overridden_waypoint_task_ignores_old_cancellation_result() -> None:
    """05 覆盖旧任务后，旧 ticket 的取消终态不得解锁新任务 GUI。"""
    window, ros = _window(_operational_snapshot(armed=True))
    try:
        window._environment_active = True
        window._connection_mode = "simulation"
        window.waypoints.replace_waypoints(((1.0, 0.0, 1.0, 0.0),), "测试")
        window._refresh()
        first_ticket = window._send_waypoints(window.waypoints.waypoints)
        second_ticket = window._send_waypoints(
            ((0.0, 0.0, 1.0, 0.0),), allow_running_override=True
        )
        assert (first_ticket, second_ticket) == (1, 2)
        ros.results.extend(
            (
                CommandResult(1, 1, "waypoints", False, "旧任务已覆盖", True),
                CommandResult(2, 2, "waypoints", True, "新任务执行中", False),
            )
        )
        window._consume_results()
        assert window._waypoint_running
        assert window._active_waypoint_ticket == 2
        assert "waypoints" in window._pending_commands
        assert window.waypoints.status_label.text() == "新任务执行中"
    finally:
        _close_window(window)


def test_gui_rejects_calibration_map_task_before_upstream_takeoff_or_manual_queue() -> None:
    """已知不支持的校准组合必须在地面可见，不锁任务或先发起飞。"""
    from ground_station_core.upstream.mapping import parse_command

    window, ros = _window(replace(_operational_snapshot(armed=False), navigation_frame="map"))
    try:
        _connect_simulation(window)
        window.waypoints.replace_waypoints((Waypoint(0.0, 0.0, 1.0, 0.0, is_calibration=True),), "测试")
        window._refresh()
        command = parse_command({"clientNo": "UAV01001", "type": 1, "commandNo": "03"}, "UAV01001")
        window._handle_upstream_command(command)
        assert not any(name == "takeoff" for name, _ in ros.calls)
        assert window._upstream_sequence is None
        assert "校准点仅支持" in window.waypoints.status_label.text()
        ros.current_snapshot = replace(ros.current_snapshot, armed=True)
        window._refresh()
        assert window._send_waypoints(window.waypoints.waypoints) is None
        assert not window._waypoint_running and "waypoints" not in window._pending_commands
        assert not any(name == "waypoints" for name, _ in ros.calls)
        assert "校准点仅支持" in window.waypoints.status_label.text()
    finally:
        _close_window(window)


def test_unknown_tag_service_rejection_is_visible_in_gui() -> None:
    """未知 Tag 的服务拒绝经真实结果队列显示到 GUI，不冒充运行或完成。"""
    window, ros = _window(_operational_snapshot(armed=True))
    controller = GroundStationRosController(source_id=ros.source_id)
    controller.command_context = ros.command_context
    try:
        window._environment_active = True
        window._connection_mode = "simulation"
        ros.request_waypoints = controller.request_waypoints
        ros.results_after = controller.results_after
        point = Waypoint(0.0, 0.0, 1.0, 0.0, is_calibration=True, calibration_tag_id=999)
        window.waypoints.replace_waypoints((point,), "测试")
        window._refresh()
        window.waypoints.send_button.click()
        ticket = window._active_waypoint_ticket
        assert ticket is not None and window._waypoint_running
        command = controller._command_queue.get_nowait()
        assert command.argument["waypoints"] == (point,)
        message = "航点 1 使用未知 Tag 999"
        response = Future()
        response.set_result(SimpleNamespace(accepted=False, message=message))
        pending = {ticket: (response, command, time.monotonic() + 6.0)}
        poll_services(pending, controller._command_results.record)
        window._refresh()
        _application().processEvents()
        assert pending == {}
        assert window.waypoints.status_label.isVisible()
        assert window.waypoints.status_label.text() == message
        assert message in window.waypoints.execution_card.toolTip()
        assert not window._waypoint_running and window._active_waypoint_ticket is None
        assert "waypoints" not in window._pending_commands
        assert window.waypoints.send_button.isEnabled()
        assert window.waypoints.completed_count == 0
        poll_services(pending, controller._command_results.record)
        assert len(controller.results_after(0)) == 1
    finally:
        _close_window(window)


def test_offline_comparison_pages_do_not_restage_or_upload() -> None:
    """02、03 对照和画布操作只能改变本地选择，失效快照不可偷偷用于执行。"""
    from ground_station_core.upstream.mapping import parse_command

    window, ros = _window(_operational_snapshot(armed=False))
    try:
        _connect_simulation(window)
        task = parse_command({
            "clientNo": "UAV01001", "type": 1, "commandNo": "02",
            "taskPoints": [{"index": 9, "photoNo": "p9", "cameraAngle": 0, "x": 1, "y": 2, "z": 1, "forwardAngle": 35}],
        }, "UAV01001")
        window._handle_upstream_command(task)
        workspace = window.workspace
        panel = window.waypoints
        received = panel.waypoints
        assert workspace.splitter.y() == 0 and not panel.source_label.text()
        assert workspace.original.table.alternatingRowColors()
        assert workspace.execution.table.alternatingRowColors()
        route = window._upstream_route
        assert route is not None
        changed = []
        panel.waypoints_changed.connect(changed.append)
        workspace.show_page(1)
        assert "index 9" in workspace.original.mapping.text()
        assert "photoNo p9" in workspace.original.mapping.text()
        workspace.show_page(2)
        assert window.preview.canvas.points == route.waypoints
        window.preview.row_selected.emit(1)
        assert workspace.execution.table.currentRow() == 1
        assert "本地插入" in workspace.execution.mapping.text()
        window.manual_button.click()
        assert window.preview.canvas.points == received
        window.manual_button.click()
        assert not changed and not ros.calls and window.preview._scene._subscriber is None
        assert panel.waypoints == received and window._upstream_route is route

        # 手动上传活动列表时，不能给只读业务页错误标注任务进度。
        workspace.submitted(received, False)
        panel.queue_progress(5, len(received))
        snapshot = replace(ros.current_snapshot, active_mode=FlightMode.WAYPOINT,
                           active_command_sequence=5, waypoint_index=1, waypoint_count=1)
        workspace.update_status(snapshot, True, None)
        assert window.preview.canvas.current == 0
        workspace.show_page(1)
        assert window.preview.canvas.current == -1
        workspace.show_page(0)

        panel._edit_waypoint(0, 1, 5.0)
        assert window._upstream_route is None
        assert "请重发 02" in workspace.notice.text()
        workspace.show_page(2)
        assert window.preview.canvas.points == route.waypoints
        assert panel.waypoints[0].x == 5.0
        window._handle_upstream_command(parse_command(
            {"clientNo": "UAV01001", "type": 1, "commandNo": "03"}, "UAV01001"
        ))
        assert not ros.calls and len(changed) == 1
        window._handle_upstream_command(task)
        assert not workspace.notice.isVisible()
        with patch("ground_station_core.qt_ui.main_window.adapt_route", side_effect=ValueError("适配失败")):
            window._handle_upstream_command(task)
        assert "适配失败" in workspace.notice.text()
        assert window._upstream_route is None and not ros.calls
    finally:
        _close_window(window)


def test_resizing_and_observing_locked_route_never_changes_flight() -> None:
    """切换列布局不提交负号；执行时选点、复制和快捷键均不改变实际目标。"""
    window, ros = _window(_operational_snapshot(armed=True))
    try:
        _connect_simulation(window)
        panel = window.waypoints
        table = panel.table
        points = (Waypoint(-9999.12, 0, 1, 0, True, True, 2147483647, True),
                  Waypoint(1, 2, 1, 0, False, True, 11, True))
        panel.replace_waypoints(points, "测试")
        assert "首次" in table.item(0, 8).toolTip()
        assert "沿窗" in table.item(1, 8).toolTip()
        changes = []
        panel.waypoints_changed.connect(changes.append)
        window.activateWindow()
        table.setCurrentCell(0, 1)
        table.editItem(table.item(0, 1))
        editor = table.viewport().findChild(NoWheelDoubleSpinBox)
        editor.setFocus()
        editor.selectAll()
        QTest.keyClicks(editor, "-")
        window.workspace_splitter.setSizes((1100, 490))
        QTest.qWait(40)
        assert table.compact and panel.properties_row.isVisible()
        assert editor.hasFocus() and editor.lineEdit().text() == "-"
        assert not table.isColumnHidden(7) and table.item(0, 7).text() == "2147483647"
        window.resize(960, 810)
        QTest.qWait(40)
        assert window.workspace_splitter.orientation() == Qt.Orientation.Vertical
        assert editor.hasFocus() and editor.lineEdit().text() == "-"
        assert not changes and panel.waypoints == points
        QTest.keyClick(editor, Qt.Key.Key_Escape)

        window.resize(1600, 920)
        window.workspace_splitter.setSizes((1100, 490))
        QTest.qWait(40)
        table.selectRow(0)
        tag = panel.property_tag
        tag.setFocus()
        tag.selectAll()
        QTest.keyClick(tag, Qt.Key.Key_Backspace)
        assert not tag.text()
        window.workspace_splitter.setSizes((600, 990))
        QTest.qWait(40)
        assert tag.hasFocus() and not tag.text() and not changes
        window.preview.row_selected.emit(1)
        assert tag.text() == "11"
        tag.setFocus()
        tag.selectAll()
        QTest.keyClick(tag, Qt.Key.Key_Backspace)
        table.setFocus()
        assert tag.text() == "11" and not panel.properties_row.isVisible()
        assert not changes and panel.waypoints == points

        window.workspace.submitted(points, False)
        window._task.queued("waypoints")
        window._task.discard("waypoints")
        panel.queue_progress(7, 2)
        panel.set_result("执行中", True)
        ros.current_snapshot = replace(
            ros.current_snapshot, active_mode=FlightMode.WAYPOINT, active_command_sequence=7,
            waypoint_count=2, waypoint_index=2
        )
        window._refresh()
        window.preview.row_selected.emit(0)
        table.setFocus()
        QTest.keyClick(table, Qt.Key.Key_C, Qt.KeyboardModifier.ControlModifier)
        assert "-9999.12" in _application().clipboard().text()
        assert "2147483647" in _application().clipboard().text()
        assert "SPACE" not in window.operations.hover_button.text()
        for key in (Qt.Key.Key_W, Qt.Key.Key_Space):
            QTest.keyClick(table, key)
        assert window.preview.canvas.current == 1 and window.preview.canvas.selected == 0
        assert table.isEnabled() and not table.item(0, 6).flags() & Qt.ItemFlag.ItemIsUserCheckable
        ros.current_snapshot = replace(ros.current_snapshot, onboard_available=False, waypoint_index=1)
        window._refresh()
        assert "上次进度" in panel.execution_card.toolTip()
        assert "最近记录" in panel.status_label.text() and panel.completed_count == 1
        assert window.preview.canvas.current == -1 and not window.preview.canvas.trace
        assert not changes and not ros.calls
    finally:
        _close_window(window)


def _inspection_command(number, shift=0):
    from ground_station_core.upstream.mapping import parse_command

    data = {"clientNo": "UAV01001", "type": 1, "commandNo": number}
    if number == "02":
        data["taskPoints"] = [
            {"index": i, "x": i + shift, "y": 1, "z": 1, "forwardAngle": 0, "cameraAngle": 0, "photoNo": 10 + i}
            for i in range(1, 4)
        ]
    return parse_command(data, "UAV01001")


def test_tag_search_is_one_shot_and_displays_motion(tmp_path) -> None:
    """人工执行提醒净空，搜索停车和复核期间不得跳过业务点。"""
    snapshot = _operational_snapshot(armed=True)
    window, ros = _window(snapshot, factory=_window_factory(tmp_path))
    window.resize(911, 512)
    try:
        window._environment_active = True
        window._connection_mode = "hardware"
        panel = window.waypoints
        points = (Waypoint(0., 0., 1., 0.), Waypoint(1., 0., 1., 0., True, True, 0))
        panel.replace_waypoints(points, "测试")
        window._refresh()
        assert panel.tag_search.isEnabled() and not panel.tag_search.isChecked()
        panel.tag_search.click()
        panel.send_button.click()
        assert "自动寻码协议不兼容" in panel.status_label.text() and not ros.calls
        ros.current_snapshot = replace(snapshot, tag_search_protocol=1)
        prompts = []
        window._confirm_action = lambda title, body, **kwargs: prompts.append(body) or True
        with patch.object(ros, "request_waypoints", return_value=71) as send:
            panel.send_button.click()
        assert "前后净空" in prompts[-1]
        for text in (prompts[-1], panel.tag_search.toolTip()):
            assert "1.00 m" in text and "1.12 m" in text
        assert send.call_args.args[0] == points
        assert send.call_args.kwargs == {
            "tag_search": True, "motion_guard": 0, "confirmed_navigation": ("odom", ""),
            "confirmed_generation": 1, "confirmed_lease_generation": 41,
        }
        assert not panel.tag_search.isChecked() and not panel.tag_search.isEnabled()
        for phase, text in (("enroute", "途中观察"), ("observe", "入点观察"), ("backward", "向后寻码"),
                            ("braking", "寻码制动"), ("recheck", "停车复核"), ("forward", "向前寻码"),
                            ("sampling", "校准采样"), ("fusion", "等待融合"), ("failed", "寻码失败")):
            ros.current_snapshot = replace(
                ros.current_snapshot, active_mode=FlightMode.WAYPOINT, active_command_sequence=71,
                active_command_source_id=ros.source_id, active_command_lease_generation=ros.lease_generation,
                waypoint_index=2, waypoint_count=2, tag_search_phase=phase, tag_search_id=0,
                tag_search_seen=True, tag_search_offset_m=-0.26, tag_search_limit_m=0.52,
                calibration_active=phase != "enroute", tag_search_detail="相机离线" if phase == "failed" else "",
            )
            window._refresh()
            status = panel.status_label.text()
            assert text in status and "Tag 0" in status and "途中已见" in status
            if phase in ("forward", "backward", "braking"):
                assert "-0.26" in status and "0.52" in status and panel.status_label.styleSheet()
            assert panel.table.row_status(1) == text == window.activity_banner.title.text()
            assert panel.completed_count == 1
        assert "相机离线" in panel.status_label.text()
        panel.update_progress(snapshot)
        assert not panel.status_label.styleSheet() and "寻码失败" not in panel.status_label.text()
    finally:
        _close_window(window)


def test_upstream_search_uses_adapted_route_and_checks_before_takeoff() -> None:
    """02 原始列表无校准。03 按适配副本核对能力，在起飞等待中冻结一次选择。"""
    window, ros = _window(_operational_snapshot(armed=False))
    try:
        _connect_simulation(window)
        panel = window.waypoints
        window._handle_upstream_command(_inspection_command("02"))
        assert not any(point.is_calibration for point in panel.waypoints)
        panel.tag_search.click()
        window._handle_upstream_command(_inspection_command("03"))
        assert not ros.calls and "自动寻码协议不兼容" in panel.status_label.text()
        ros.current_snapshot = replace(ros.current_snapshot, tag_search_protocol=1)
        window._handle_upstream_command(_inspection_command("02"))
        panel.tag_search.setChecked(True)
        window._handle_upstream_command(_inspection_command("03"))
        sequence = window._upstream_sequence
        assert sequence.plan.tag_search and not panel.tag_search.isChecked()
        assert any(point.is_calibration for point in sequence.plan.waypoints)
        ros.current_snapshot = replace(_operational_snapshot(armed=True), tag_search_protocol=1)
        ros.results.append(CommandResult(1, 1, "takeoff", True, "完成"))
        with patch.object(ros, "request_waypoints", return_value=2) as send:
            window._refresh()
        assert send.call_args.args[0] == sequence.plan.waypoints
        assert send.call_args.args[4] == sequence.plan.photo_nos
        assert send.call_args.kwargs == {
            "tag_search": True, "motion_guard": 0, "confirmed_navigation": ("odom", ""),
            "confirmed_generation": 1, "confirmed_lease_generation": 41,
        }
        assert ("mission", (2, "inspection", sequence.plan.point_indexes)) in window._upstream.calls
        with patch.object(ros, "request_waypoints", return_value=3) as return_home:
            assert window._start_return_sequence("return", ros.current_snapshot)
        assert "tag_search" not in return_home.call_args.kwargs
        assert len(return_home.call_args.args[0]) == 1
    finally:
        _close_window(window)


def test_compact_comparison_pages_keep_three_rows_and_business_info() -> None:
    """短屏只在表内滚动，两个只读对照页均保留来源、业务标识与 XYZ。"""
    window, ros = _window(_operational_snapshot(armed=False))
    try:
        window.resize(911, 512)
        _connect_simulation(window)
        window._handle_upstream_command(_inspection_command("02"))
        workspace = window.workspace
        for index, page in enumerate((workspace.original, workspace.execution), 1):
            workspace.show_page(index)
            _application().processEvents()
            page.table.selectRow(1)
            assert page.origin.isVisible() and page.mapping.isVisible()
            assert page.mapping.visibleRegion().boundingRect().contains(page.mapping.rect())
            assert workspace.pages.currentWidget().verticalScrollBar().maximum() == 0
            assert all(not page.table.isColumnHidden(col) for col in (1, 2, 3))
            assert page.table.viewport().height() >= sum(page.table.rowHeight(i) for i in range(3))
            assert ("photoNo 12" if index == 1 else "本地插入") in page.mapping.text()
        window.resize(1366, 768)
        _application().processEvents()
        assert workspace.execution.title_label.isVisible() and not ros.calls
    finally:
        _close_window(window)


def test_inspection_wait_preserves_route_and_business_identity() -> None:
    """03 等待期间拒绝第二份 02 和编辑，保留原序列、目标、业务号及接管。"""
    window, ros = _window(_operational_snapshot(armed=False))
    try:
        window.resize(1366, 768)
        _connect_simulation(window)
        panel = window.waypoints
        window._handle_upstream_command(_inspection_command("02"))
        window._handle_upstream_command(_inspection_command("03"))
        frozen = window.workspace.execution.route
        assert frozen.waypoints[0].x == 1 and len(frozen.waypoints) == 5
        window._handle_upstream_command(_inspection_command("02", 20))
        assert window.workspace.execution.route is frozen
        assert not any(b.isEnabled() for b in (panel.clear_button, panel.down_button, panel.import_button))
        panel.table.selectRow(0)
        panel.down_button.click()
        panel.clear_button.click()
        assert panel.waypoints == frozen.waypoints
        ros.current_snapshot = _operational_snapshot(armed=True)
        ros.results.append(CommandResult(1, 1, "takeoff", True, "完成"))
        window._refresh()
        assert ros.calls[-1][1][0] == frozen.waypoints
        assert ros.calls[-1][1][4] == frozen.photo_nos
        assert window._upstream_sequence.plan.point_indexes == frozen.point_indexes
        canvas = window.preview.canvas
        canvas.grab()
        assert len(canvas.centers) == 5 and all(canvas.rect().contains(p.toPoint()) for p in canvas.centers)
        window.workspace.show_page(2)
        ros.current_snapshot = replace(ros.current_snapshot, active_mode=FlightMode.WAYPOINT,
                                       active_command_source_id=ros.source_id, active_command_lease_generation=ros.lease_generation,
                                       active_command_sequence=2, waypoint_index=2, waypoint_count=5)
        window._refresh()
        assert window.preview.canvas.current == 1
        assert window.operations.land_button.isEnabled() and window.operations.hover_button.isEnabled()
        assert "已排队" not in window.activity_banner.message_label.text()
        window.operations.hover_button.click()
        assert ros.calls[-1][0] == "hover"
        ros.results.append(CommandResult(2, 2, "waypoints", False, "已接管"))
        window._refresh()
        assert window._upstream_sequence is None and panel.clear_button.isEnabled()
    finally:
        _close_window(window)


@pytest.mark.parametrize("view", ["original", "pan", "drag", "follow"])
def test_inspection_fit_respects_the_operator_view(view) -> None:
    """02 查看页延后取景，手动相机、正在拖动或跟随时不抢占视角。"""
    window, ros = _window(_operational_snapshot(armed=False))
    try:
        window.resize(1366, 768)
        # 跟随须从同一隔离场景和域取位姿，不能用未绑定的宿主预览。
        window.preview.bind_source(None, **_local_preview_sources())
        ros.domain_id = SIMULATION_DOMAIN_ID
        _connect_simulation(window)
        window._handle_upstream_command(_inspection_command("02"))
        workspace = window.workspace
        canvas = window.preview.canvas
        camera = canvas.camera
        if view == "original":
            workspace.show_page(1)
        elif view == "pan":
            camera.pan(QPointF(45, -21))
        elif view == "drag":
            QTest.mousePress(canvas, Qt.MouseButton.LeftButton)
            assert canvas.interacting
        else:
            canvas.set_follow(True)
            assert canvas.following
        previous = camera.focus, camera.scale
        window._handle_upstream_command(_inspection_command("03"))
        assert (camera.focus, camera.scale) == previous
        assert canvas.following == (view == "follow")
        if view == "drag":
            QTest.mouseRelease(canvas, Qt.MouseButton.LeftButton)
        if view == "original":
            assert len(canvas.points) == 3
            workspace.show_page(2)
            canvas.grab()
            assert len(canvas.centers) == 5 and all(canvas.rect().contains(p.toPoint()) for p in canvas.centers)
        else:
            workspace.show_page(2)
            assert (camera.focus, camera.scale) == previous
    finally:
        _close_window(window)


def test_progress_distinguishes_pending_rejected_and_external_mission() -> None:
    """上一任务和旁观的目标不能投影到新列表，即使点数相同。"""
    previous = replace(_operational_snapshot(armed=True), waypoint_count=5, waypoint_index=5)
    window, ros = _window(previous)
    try:
        _connect_simulation(window)
        panel = window.waypoints
        panel.complete_progress(5, 5)
        panel.replace_waypoints(((1., 0., 1., 0.), (2., 0., 1., 0.)), "新任务")
        window._refresh()
        ticket = window._send_waypoints(panel.waypoints)
        assert "等待" in panel.progress_summary and panel._submitted_count == 2
        ros.current_snapshot = replace(previous, active_mode=FlightMode.WAYPOINT,
                                       active_command_sequence=77, waypoint_count=2, waypoint_index=2)
        window._refresh()
        assert panel.completed_count == 0 and window.preview.canvas.current == -1
        ros.current_snapshot = previous
        ros.results.append(CommandResult(1, ticket, "waypoints", False, "拒绝测试"))
        window._refresh()
        assert "拒绝" in panel.status_label.text() and "0/5" not in panel.progress_summary
        panel.clear_waypoints()
        ros.current_snapshot = replace(previous, active_mode=FlightMode.WAYPOINT, waypoint_index=3,
                                       active_command_sequence=76, control_authority=False)
        window._refresh()
        assert "3/5" in panel.status_label.text() and "未关联" in panel.status_label.text()
        assert window.preview.canvas.current == -1
    finally:
        _close_window(window)


def test_conflict_stops_pose_capture_and_calibration_history_does_not_move() -> None:
    """发布者冲突期间禁用采点，恢复唯一定位后允许无控制权采集。"""
    state = replace(_operational_snapshot(armed=True), control_authority=False, waypoint_index=3,
                    calibration_job_id="last", calibration_detail="上一步完成")
    window, ros = _window(replace(state, endpoint_conflict=True))
    try:
        _connect_simulation(window)
        panel = window.waypoints
        assert panel.add_button.isEnabled() and not panel.add_current_button.isEnabled()
        assert "冲突" in panel.add_current_button.toolTip()
        ros.current_snapshot = state
        window._refresh()
        panel.add_current_button.click()
        assert len(panel.waypoints) == 1
        window._refresh()
        assert panel.status_label.isHidden()
        assert "最近校准" in panel.execution_card.toolTip() and "#3" not in panel.execution_card.toolTip()
    finally:
        _close_window(window)


def test_avoidance_execution_supersedes_wait_only_for_its_own_active_task() -> None:
    """SITL 中收到等待回执后，机载可能只用状态报恢复，不能用它抹去其他任务或告警。"""
    window, ros = _window(_operational_snapshot(armed=True))
    try:
        window._connection_mode = "simulation"
        window._environment_active = True
        panel = window.waypoints
        panel.replace_waypoints(((3., 0., 1.3, 0.),), "测试")
        window._refresh()
        ticket = window._send_waypoints(panel.waypoints)
        wait = "避障制动等待：等待当前航点的新鲜规划/通道结果"
        ros.results.append(CommandResult(1, ticket, "waypoints", True, wait, False))
        executing = replace(ros.current_snapshot, active_mode=FlightMode.WAYPOINT,
                            active_command_source_id=ros.source_id, active_command_lease_generation=ros.lease_generation,
                            active_command_sequence=ticket, waypoint_count=1, waypoint_index=1,
                            flight_strategy=1, avoidance_state=2, avoidance_detail="参考有效")
        ros.current_snapshot = replace(executing, active_command_sequence=ticket + 1)
        window._refresh()
        assert wait in panel.status_label.text()
        ros.current_snapshot = replace(executing, avoidance_state=3, avoidance_detail="制动")
        window._refresh()
        assert window.readiness.text() == "避障等待中" and "制动" in window.activity_banner.message_label.text()
        ros.current_snapshot = executing
        window._refresh()
        assert "执行中" in panel.status_label.text() and wait not in panel.status_label.text()
        assert window.readiness.text() == "航点执行中" and "正在前往航点 1 / 1" in window.activity_banner.message_label.text()
        panel.set_result(wait, running=True)
        window.activity_banner.set_message("其他告警", LogLevel.WARN)
        window._refresh()
        assert window.activity_banner.message_label.text() == "其他告警"
        ros.results.append(CommandResult(2, ticket, "waypoints", False, "未能完成任务"))
        window._refresh()
        assert "未能完成任务" in panel.status_label.text()
        panel.set_result("航点任务完成，机载端保持末航点", running=False)
        panel.update_progress(replace(executing, active_mode=FlightMode.HOVER,
                                      avoidance_state=0, avoidance_detail=""))
        assert panel.status_label.text() == "航点任务完成，机载端保持末航点"
    finally:
        _close_window(window)


def test_route_buttons_replace_points_and_tags_together(tmp_path: Path) -> None:
    """右下角按钮往返完整航线，取消和解析失败保留旧值，拖入旧文件清掉 Tag。"""
    window, _ros = _window(_operational_snapshot(armed=True))
    try:
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()
        panel = window.waypoints
        path = tmp_path / "route.csv"
        path.write_text(
            "index,x,y,z,yaw,is_inspection,is_calibration,calibration_tag_id,continue_window,"
            "tag_x,tag_y,tag_z,tag_yaw_deg,tag_size_m\n"
            "1,2,3,1,90,true,true,4,false,2.05,3,0,-45,0.16\n"
        )
        window._confirm_action = lambda *_args, **_kwargs: True
        with patch("ground_station_core.qt_ui.main_window.QFileDialog.getOpenFileName",
                   return_value=(str(path), "")):
            panel.import_button.click()
        original = panel.route
        assert original.tags == {4: RouteTag(2.05, 3., 0., -45., .16)}
        assert original.waypoints[0].calibration_tag_id == 4
        destination = tmp_path / "saved.csv"
        with patch("ground_station_core.qt_ui.main_window.QFileDialog.getSaveFileName",
                   return_value=(str(destination), "")):
            panel.export_button.click()
        assert load_route_file(destination) == original
        path.write_text(path.read_text().replace("0.16", "-1"))
        with patch.object(window, "_show_waypoint_import_error") as error:
            window._import_dropped_waypoint_files((path,))
            error.assert_called_once()
        assert panel.route == original
        path.write_text("index,x,y,z,yaw\n1,0,0,1,0\n")
        window._confirm_action = lambda *_args, **_kwargs: False
        window._import_dropped_waypoint_files((path,))
        assert panel.route == original
        window._confirm_action = lambda *_args, **_kwargs: True
        window._import_dropped_waypoint_files((path,))
        assert not panel.route.tags and panel.waypoints[0].x == 0
    finally:
        _close_window(window)
