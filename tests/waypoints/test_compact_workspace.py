"""V5 短屏航点表与固定执行区回归。只注入 Qt 测试替身。"""

from dataclasses import replace

from PySide6.QtCore import QPoint
from PySide6.QtTest import QTest

from ground_station_core.models import FlightMode
from ground_station_core.waypoint_io import Waypoint
from tests.support.qt import _close_window, _operational_snapshot, _window


def _visible(widget) -> bool:
    """排除仅被标注为可见、实际位于滚动视口外的控件。"""
    return widget.isVisible() and widget.visibleRegion().boundingRect().contains(widget.rect())


def test_compact_running_task_keeps_rows_and_actions_in_view() -> None:
    """1366×768、150% 缩放时，日志展开仍可核对三个完整点和固定进度。"""
    window, ros = _window(_operational_snapshot(armed=True))
    try:
        window.resize(911, 512)
        window._initialize_simulation()
        panel = window.waypoints
        points = tuple(Waypoint(i, 2 * i, 1, 0, True, True, i + 7, bool(i)) for i in range(5))
        panel.replace_waypoints(points, "测试")
        window._refresh()
        QTest.qWait(40)
        assert _visible(panel.send_button) and panel.send_button.isEnabled()
        panel.tools_button.click()
        window.workspace.submitted(points, False)
        window._waypoint_running = True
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
        assert panel.progress.value() == 1 and "1/5" in panel.progress.format()
        assert "等待确认" in panel.status_label.text()
        table = panel.table
        assert _visible(table.viewport())
        assert table.viewport().height() >= sum(table.rowHeight(i) for i in range(3))
        assert table.item(1, 0).text().endswith("▶")
        fixed = (panel.progress, panel.send_button, panel.status_label,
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
    window, ros = _window(_operational_snapshot(armed=False))
    try:
        window.resize(911, 512)
        window._initialize_simulation()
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
            panel.down_button, panel.remove_button, panel.progress, panel.send_button,
        ))
        panel.parameters_button.click()
        QTest.qWait(40)
        assert _visible(panel.reference_combo) and _visible(panel.backend_combo)
        assert _visible(panel.progress) and _visible(panel.send_button)
        panel.parameters_button.click()
        QTest.qWait(40)
        assert _visible(panel.table.viewport())
        dense_height = panel.table.rowHeight(0)
        window.resize(1280, 720)
        QTest.qWait(40)
        assert not panel.tools_button.isVisible()
        assert _visible(panel.x_input) and panel.x_input.value() == -2.5
        assert _visible(panel.import_button) and _visible(panel.progress)
        assert panel.table.rowHeight(0) > dense_height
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


def test_compact_long_values_only_scroll_inside_the_table() -> None:
    """长坐标与大号 Tag 使表格出现横向滚动时，外层进度和执行按钮不随之平移。"""
    window, ros = _window(_operational_snapshot(armed=True))
    try:
        window.resize(911, 512)
        window._initialize_simulation()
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
        assert _visible(panel.progress) and _visible(panel.send_button)
        assert panel.send_button.mapTo(window, QPoint()) == position
        assert panel.table.item(0, 7).text() == "2147483647"
        assert panel.table.viewport().rect().contains(panel.table.visualItemRect(panel.table.item(0, 7)))
        assert not ros.calls
    finally:
        _close_window(window)
