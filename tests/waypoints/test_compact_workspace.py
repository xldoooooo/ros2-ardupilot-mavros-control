"""ground_station 短屏航点表与固定执行区回归。只注入 Qt 测试替身。"""

from dataclasses import replace

from PySide6.QtCore import QPoint
from PySide6.QtTest import QTest

from ground_station_core.models import CommandResult, FlightMode
from ground_station_core.waypoint_io import Waypoint
from tests.support.qt import (
    _close_window,
    _connect_simulation,
    _operational_snapshot,
    _window,
)


def _visible(widget) -> bool:
    """排除仅被标注为可见、实际位于滚动视口外的控件。"""
    return widget.isVisible() and widget.visibleRegion().boundingRect().contains(widget.rect())


def test_waypoint_execution_and_hover_keep_the_same_workspace_height() -> None:
    """常规执行和悬停接管不挤压预览或表格，历史校准仅在进度提示中。"""
    window, ros = _window(_operational_snapshot(armed=True))
    try:
        window.resize(1600, 1020)
        _connect_simulation(window)
        panel = window.waypoints
        panel.replace_waypoints(tuple(Waypoint(i, 0, 1, 0) for i in range(6)), "测试")
        window._refresh()
        QTest.qWait(40)
        splitter = window.workspace.splitter
        baseline = splitter.geometry(), panel.table.viewport().height()
        assert splitter.y() == 0 and panel.source_label.isHidden()
        ticket = window._send_waypoints(panel.waypoints)
        assert ticket is not None
        hover = replace(ros.current_snapshot, calibration_detail="仿真校准：5 秒等待完成")
        ros.current_snapshot = replace(
            hover, active_mode=FlightMode.WAYPOINT, active_command_sequence=ticket,
            active_command_source_id=ros.source_id, active_command_lease_generation=ros.lease_generation,
            waypoint_count=6, waypoint_index=3,
        )
        ros.results.append(CommandResult(1, ticket, "waypoints", True, "前往航点 3/6", False))
        window._refresh()
        QTest.qWait(40)
        assert panel.source_label.text() == "只读"
        assert panel.status_label.isHidden() and window.preview.canvas.current == 2
        assert (splitter.geometry(), panel.table.viewport().height()) == baseline

        message = "当前任务已被悬停命令覆盖"
        ros.current_snapshot = hover
        ros.results.append(CommandResult(2, ticket, "waypoints", False, message))
        window._refresh()
        QTest.qWait(40)
        assert (splitter.geometry(), panel.table.viewport().height()) == baseline
        assert panel.source_label.isHidden() and panel.status_label.isHidden()
        assert panel.completed_count == 2 and panel.progress_summary == "任务未完成"
        assert message in panel.execution_card.toolTip() and "最近校准" in panel.execution_card.toolTip()
        assert message in window.activity_banner.message_label.text()
        assert window.preview.canvas.current == -1

        ticket = window._send_waypoints(panel.waypoints)
        assert ticket is not None
        assert message not in panel.execution_card.toolTip()
        ros.results.append(CommandResult(3, ticket, "waypoints", False, "任务因机载安全保护取消"))
        window._refresh()
        assert panel.status_label.isVisible() and panel.status_label.text() == "任务因机载安全保护取消"
    finally:
        _close_window(window)


def test_compact_running_task_keeps_rows_and_actions_in_view() -> None:
    """1366×768、150% 缩放时，日志展开仍可核对三个完整点和顶部目标。"""
    window, ros = _window(_operational_snapshot(armed=True))
    try:
        window.resize(911, 512)
        _connect_simulation(window)
        panel = window.waypoints
        points = tuple(Waypoint(i, 2 * i, 1, 0, True, True, i + 7, bool(i)) for i in range(5))
        panel.replace_waypoints(points, "测试")
        window._refresh()
        QTest.qWait(40)
        assert _visible(panel.send_button) and panel.send_button.isEnabled()
        panel.tools_button.click()
        window.workspace.submitted(points, False)
        window._task.queued("waypoints")
        window._task.discard("waypoints")
        panel.queue_progress(7, len(points))
        panel.set_result("前往航点 2/5", running=True)
        ros.current_snapshot = replace(
            ros.current_snapshot, active_mode=FlightMode.WAYPOINT, active_command_sequence=7,
            waypoint_count=5, waypoint_index=2, calibration_active=True,
            calibration_detail="自动校准已应用，等待确认",
        )
        window._refresh()
        QTest.qWait(40)

        assert window.log_panel.isVisible()
        assert not panel.tools_button.isChecked()
        assert not panel.send_button.isEnabled()
        assert panel.completed_count == 1 and "1/5" in panel.progress_summary
        assert "等待确认" in panel.status_label.text()
        table = panel.table
        assert _visible(table.viewport())
        assert table.viewport().height() >= sum(table.rowHeight(i) for i in range(3))
        assert table.row_status(1) == "校准中" and not table._pulse.isActive()
        fixed = (window.activity_banner, panel.send_button, panel.status_label,
                 window.operations.hover_button, window.operations.land_button)
        assert all(_visible(widget) for widget in fixed)
        positions = [widget.mapTo(window, QPoint()) for widget in fixed]
        table.scrollToBottom()
        QTest.qWait(30)
        assert table.verticalScrollBar().value() > 0
        assert positions == [widget.mapTo(window, QPoint()) for widget in fixed]
        window.resize(1280, 720)
        panel.parameters_button.click()
        QTest.qWait(40)
        assert _visible(panel.reference_combo) and _visible(panel.backend_combo)
        assert all(_visible(widget) for widget in fixed)
        assert panel.waypoints == points and not ros.calls
    finally:
        _close_window(window)


def test_compact_editor_and_parameters_keep_inputs_across_resize() -> None:
    """短屏工具仍可新增、排序和导入导出，切换参数及宽屏不替换控件或草稿。"""
    window, ros = _window(replace(_operational_snapshot(armed=False), path_follow_available=True))
    try:
        window.resize(911, 512)
        _connect_simulation(window)
        panel = window.waypoints
        QTest.qWait(40)
        assert _visible(panel.tools_button)
        panel.tools_button.click()
        panel.x_input.setValue(3.25)
        panel.add_button.click()
        panel.x_input.setValue(-2.5)
        panel.add_button.click()
        panel.up_button.click()
        QTest.qWait(40)
        assert [point.x for point in panel.waypoints] == [-2.5, 3.25]
        assert all(_visible(control) for control in (
            panel.add_button, panel.add_current_button, panel.import_button, panel.export_button,
            panel.down_button, panel.remove_button, window.activity_banner, panel.send_button,
        ))
        panel.parameters_button.click()
        QTest.qWait(40)
        assert _visible(panel.reference_combo) and _visible(panel.backend_combo)
        assert _visible(panel.strategy_combo) and _visible(panel.send_button)
        assert _visible(panel.mode_combo) and _visible(panel.tracking_combo)
        assert _visible(panel.motion_guard_combo) and _visible(panel.motion_guard_summary)
        panel.mode_combo.setCurrentIndex(1)
        QTest.qWait(40)
        assert _visible(panel.mode_combo) and _visible(panel.path_description)
        assert _visible(panel.motion_guard_combo) and _visible(panel.motion_guard_summary)
        assert not any(widget.isVisible() for widget in (
            panel.reference_combo, panel.tracking_combo, panel.backend_combo,
        ))
        panel.parameters_button.click()
        QTest.qWait(40)
        assert _visible(panel.parameters_button) and "路径跟随" in panel.parameters_button.text()
        assert _visible(panel.table.viewport())
        row_height = panel.table.rowHeight(0)
        window.resize(1280, 720)
        QTest.qWait(40)
        assert not panel.tools_button.isVisible()
        assert _visible(panel.x_input) and panel.x_input.value() == -2.5
        assert _visible(panel.import_button) and _visible(panel.strategy_combo)
        assert panel.table.rowHeight(0) == row_height
        assert all(not panel.table.isColumnHidden(column) for column in (1, 2, 3))
        panel.x_input.setFocus()
        panel.x_input.selectAll()
        QTest.keyClicks(panel.x_input, "-")
        window.resize(911, 512)
        QTest.qWait(40)
        assert _visible(panel.x_input) and panel.x_input.hasFocus()
        assert panel.x_input.cleanText() == "-"
        assert not ros.calls
    finally:
        _close_window(window)


def test_waypoint_row_height_stays_fixed_when_route_length_changes() -> None:
    """同一窗口增减航点只改变滚动范围，已有行和新行保持等高。"""
    window, _ = _window(_operational_snapshot(armed=False))
    try:
        window.resize(1600, 1020)
        _connect_simulation(window)
        panel = window.waypoints
        points = tuple(Waypoint(i, 0, 1, 0) for i in range(26))
        panel.replace_waypoints(points[:4], "短航线")
        QTest.qWait(40)
        table = panel.table
        height = table.rowHeight(0)
        for route in (points, points[:4]):
            panel.replace_waypoints(route, "测试")
            QTest.qWait(40)
            assert {table.rowHeight(i) for i in range(len(route))} == {height}
    finally:
        _close_window(window)


def test_compact_long_values_only_scroll_inside_the_table() -> None:
    """长坐标与大号 Tag 使表格出现横向滚动时，外层策略和执行按钮不随之平移。"""
    window, ros = _window(_operational_snapshot(armed=True))
    try:
        window.resize(911, 480)
        _connect_simulation(window)
        panel = window.waypoints
        point = Waypoint(-9999.12, 9999.99, 1, 0, True, True, 2147483647, True)
        panel.replace_waypoints((point,) * 6, "测试")
        window.workspace_splitter.setSizes((372, 480))
        window._refresh()
        QTest.qWait(40)
        bar = panel.table.horizontalScrollBar()
        assert bar.maximum() > 0
        position = panel.send_button.mapTo(window, QPoint())
        bar.setValue(bar.maximum())
        assert _visible(panel.strategy_combo) and _visible(panel.send_button)
        assert panel.send_button.mapTo(window, QPoint()) == position
        assert panel.table.item(0, 7).text() == "2147483647"
        assert panel.table.viewport().rect().contains(panel.table.visualItemRect(panel.table.item(0, 7)))
        assert not ros.calls
    finally:
        _close_window(window)
