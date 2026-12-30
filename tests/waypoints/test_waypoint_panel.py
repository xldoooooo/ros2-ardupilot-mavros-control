"""独立航点面板的类型属性与 CSV 往返回归，不启动 ROS 或连接设备。"""

from __future__ import annotations

import math
from dataclasses import replace
from pathlib import Path

import pytest
from PySide6.QtCore import QEvent, QPoint, Qt
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QLineEdit

from ground_station_core.config import MAX_WAYPOINT_COUNT
from ground_station_core.models import CommandResult, FlightMode, VehicleSnapshot
from ground_station_core.qt_ui.state import derive_availability
from ground_station_core.qt_ui.theme import apply_theme
from ground_station_core.qt_ui.waypoint_panel import WaypointPanel
from ground_station_core.waypoint_io import (
    RouteTag,
    Waypoint,
    load_waypoint_file,
    save_waypoint_file,
)
from tests.support.qt import _close_window, _operational_snapshot, _window, _window_factory


@pytest.fixture
def simulation_window(tmp_path: Path):
    """用仿真替身保留 ground_station 正常的刷新、编辑及内置预览信号。"""
    window, ros = _window(
        _operational_snapshot(armed=False), factory=_window_factory(tmp_path),
    )
    try:
        window._timer.stop()
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()
        yield window, ros
    finally:
        _close_window(window)


def test_waypoint_limit_protects_both_inputs_and_recovers(simulation_window) -> None:
    """手动和当前位置共用上限，刷新不解锁，删除后按当前姿态有效性恢复。"""
    window, ros = simulation_window
    panel = window.waypoints
    initial = tuple(
        Waypoint(i + .123456, 0., 1., .345678, True, True, i, True)
        for i in range(MAX_WAYPOINT_COUNT - 1)
    )
    pose = Waypoint(1.234567, -2.345678, 3.456789, -.456789)
    ros.current_snapshot = replace(ros.current_snapshot, x=pose.x, y=pose.y, z=pose.z, yaw=pose.yaw)
    panel.replace_waypoints(initial, "CSV")
    window._refresh()
    panel.add_button.click()
    expected = initial + (Waypoint(0., 0., 1., 0.),)
    assert panel.waypoints == expected
    assert window.preview.canvas.points == expected and not ros.calls
    changes = []
    panel.waypoints_changed.connect(changes.append)
    for _ in range(3):
        window._refresh()
    for button in (panel.add_button, panel.add_current_button):
        button.click()
    assert panel.waypoints == expected
    assert not changes and not ros.calls
    for button in (panel.add_button, panel.add_current_button):
        assert not button.isEnabled() and "上限" in button.toolTip()
        assert str(MAX_WAYPOINT_COUNT) in button.toolTip()
    panel._add_waypoint()
    panel._add_current_waypoint()
    assert not changes and panel.waypoints == expected and not ros.calls

    ros.current_snapshot = replace(ros.current_snapshot, local_position_valid=False)
    window._refresh()
    panel.remove_button.click()
    assert window.preview.canvas.points == panel.waypoints == initial
    assert panel.add_button.isEnabled() and not panel.add_current_button.isEnabled()
    assert "上限" not in panel.add_button.toolTip()
    ros.current_snapshot = replace(ros.current_snapshot, local_position_valid=True)
    window._refresh()
    assert panel.add_current_button.isEnabled() and "上限" not in panel.add_current_button.toolTip()
    panel.add_current_button.click()
    assert panel.waypoints == initial + (pose,)
    assert panel.table.currentRow() == MAX_WAYPOINT_COUNT - 1
    assert panel.table.item(0, 8).checkState() == Qt.CheckState.Checked
    assert len(changes) == 2
    assert window.preview.canvas.points == panel.waypoints and not ros.calls


def test_waypoint_limit_follows_csv_replacement_and_clear(simulation_window, tmp_path) -> None:
    """从文件导入满额列表，拒绝超长替换，换为短列表和清空后恢复添加。"""
    window, ros = simulation_window
    panel = window.waypoints
    points = (Waypoint(0., 0., 1., 0.),) * MAX_WAYPOINT_COUNT
    path = save_waypoint_file(tmp_path / "full.csv", points)
    notices = []
    window._show_notice = lambda title, message, icon: notices.append(message)
    window._confirm_action = lambda *args, **kwargs: True
    window._import_waypoint_file(path)
    assert not notices and window.preview.canvas.points == panel.waypoints == points
    assert not panel.add_button.isEnabled() and not panel.add_current_button.isEnabled()

    with path.open("a", encoding="utf-8") as csv:
        csv.write(f"{MAX_WAYPOINT_COUNT + 1},1,0,1,0,false,false,0,false\n")
    window._import_waypoint_file(path)
    assert len(notices) == 1 and str(MAX_WAYPOINT_COUNT) in notices[0]
    assert panel.waypoints == points

    panel.replace_waypoints(points[:-1], "CSV")
    assert panel.add_button.isEnabled() and panel.add_current_button.isEnabled()
    panel.add_current_button.click()
    assert len(panel.waypoints) == MAX_WAYPOINT_COUNT
    assert not panel.add_button.isEnabled() and not panel.add_current_button.isEnabled()
    panel.clear_waypoints()
    assert not panel.waypoints and not window.preview.canvas.points
    assert panel.add_button.isEnabled() and panel.add_current_button.isEnabled()
    assert not ros.calls


@pytest.mark.parametrize("action", ["edit", "flags", "add", "remove", "replace", "clear"])
def test_draft_changes_preserve_execution_feedback(simulation_window, action) -> None:
    """编辑记录走 ground_station 的航点日志，不能顶掉执行区的校准信息、可靠失败及其原因。"""
    window, ros = simulation_window
    panel = window.waypoints
    ros.current_snapshot = _operational_snapshot(armed=True)
    panel.add_button.click()
    window._refresh()
    panel.send_button.click()
    assert [name for name, _ in ros.calls] == ["waypoints"]
    ros.results.append(CommandResult(1, 1, "waypoints", False, "航点失败：相机离线"))
    ros.current_snapshot = replace(
        ros.current_snapshot, waypoint_index=1, waypoint_count=1, calibration_active=True,
        calibration_job_id="job-42", calibration_detail="等待融合",
    )
    window._refresh()
    status = panel.status_label.text()
    assert panel.status_label.isVisible()
    assert "job-42" in status and "等待融合" in status and "相机离线" in status
    if action == "edit":
        panel._edit_waypoint(0, 1, 1.25)
        assert panel.waypoints[0].x == 1.25
    elif action == "flags":
        panel.table.item(0, 5).setCheckState(Qt.CheckState.Checked)
        assert panel.waypoints[0].is_inspection
    elif action == "add":
        panel.add_button.click()
        assert len(panel.waypoints) == 2
    elif action == "remove":
        panel.remove_button.click()
        assert not panel.waypoints
    elif action == "replace":
        panel.replace_waypoints(panel.waypoints, "CSV")
    else:
        panel.clear_waypoints()
    edits = [e.message for e in window.event_log.snapshot() if e.source == "waypoint-editor"]
    assert "添加" in edits[-2]
    expected = {"edit": "修改", "flags": "修改", "add": "添加", "remove": "删除",
                "replace": "导入", "clear": "清空"}
    assert expected[action] in edits[-1]
    assert panel.status_label.isVisible() and panel.status_label.text() == status
    ros.current_snapshot = replace(ros.current_snapshot, calibration_active=False, calibration_detail="")
    window._refresh()
    assert panel.status_label.isVisible() and panel.status_label.text() == "航点失败：相机离线"
    assert [name for name, _ in ros.calls] == ["waypoints"]


@pytest.mark.parametrize("final_count", [0, 1])
def test_retry_replaces_failure_and_new_draft_retires_success(simulation_window, final_count) -> None:
    """旧失败保留至重新提交；无论回执有无最终计数，不能用旧成功标识同等长的新草稿。"""
    window, ros = simulation_window
    panel = window.waypoints
    ros.current_snapshot = _operational_snapshot(armed=True)
    panel.add_button.click()
    window._refresh()
    panel.send_button.click()
    ros.results.append(CommandResult(1, 1, "waypoints", False, "相机离线"))
    window._refresh()
    panel._edit_waypoint(0, 1, 1.25)
    window._refresh()
    assert panel.status_label.text() == "相机离线"
    assert "相机离线" in panel.execution_card.toolTip()

    panel.send_button.click()
    assert window._active_waypoint_ticket == 2
    assert "相机离线" not in panel.status_label.text() + panel.execution_card.toolTip()
    ros.results.extend([
        CommandResult(2, 1, "waypoints", False, "迟到旧失败"),
        CommandResult(3, 2, "waypoints", True, "航点任务完成", True, final_count, final_count),
    ])
    window._refresh()
    assert "航点任务完成" in panel.execution_card.toolTip()
    assert "迟到旧失败" not in panel.status_label.text() + panel.execution_card.toolTip()
    assert panel.completed_count == panel.table.completed_count == final_count

    replacement = (Waypoint(4., 0., 1., 0.),)
    panel.replace_waypoints(replacement, "CSV")
    assert window.preview.canvas.points == replacement
    assert panel.completed_count == panel.table.completed_count == 0
    assert "航点任务完成" not in panel.status_label.text() + panel.execution_card.toolTip()
    ros.results.append(CommandResult(4, 2, "waypoints", True, "迟到旧成功", True, 1, 1))
    window._refresh()
    assert panel.progress_summary == "尚未执行"
    assert panel.table.row_status(0) != "已完成"
    assert not panel.status_label.isVisible()
    assert "迟到旧成功" not in panel.execution_card.toolTip()
    assert [name for name, _ in ros.calls] == ["waypoints", "waypoints"]


def test_unmapped_return_success_does_not_follow_draft_edits(simulation_window) -> None:
    """返航没有表格行关联，编辑本地列表也要清掉执行区的返航成功计数。"""
    window, ros = simulation_window
    panel = window.waypoints
    assert not panel.waypoints and not panel.status_label.isVisible()
    ros.current_snapshot = _operational_snapshot(armed=True)
    panel.add_button.click()
    window._refresh()
    ticket = window._send_waypoints(
        (Waypoint(1., 2., 1., 0.),), local_coordinates=True, upstream=True,
    )
    assert ticket is not None
    ros.results.append(CommandResult(1, ticket, "waypoints", True, "返航任务完成", True, 1, 1))
    window._refresh()
    assert "返航任务完成" in panel.execution_card.toolTip()
    assert panel.completed_count == 1 and panel.table.completed_count == 0
    panel._edit_waypoint(0, 1, 1.25)
    window._refresh()
    assert panel.waypoints[0].x == 1.25
    assert panel.progress_summary == "尚未执行" and panel.completed_count == 0
    assert "返航任务完成" not in panel.execution_card.toolTip()
    assert not panel.status_label.isVisible()


@pytest.mark.parametrize("column, text", [(1, ""), (1, "12.45"), (7, ""), (7, "27")])
@pytest.mark.parametrize("button, order, selected", [
    ("up_button", (1, 0, 2), 0),
    ("down_button", (0, 2, 1), 2),
    ("add_button", (0, 1, 2, 3), 3),
    ("remove_button", (0, 2), 1),
])
def test_edits_before_enter_keep_selection_and_preview(
    simulation_window, column: int, text: str, button: str, order: tuple[int, ...], selected: int,
) -> None:
    """编辑器尚未按回车时增删或移动，保留最后有效值、其他分量精度及预览顺序。"""
    window, ros = simulation_window
    panel = window.waypoints
    table = panel.table
    points = [
        Waypoint(i + .123456, 2.012345, 1.123456, -.123456, i == 1, i != 1, i, i != 2)
        for i in range(3)
    ]
    panel.replace_waypoints(tuple(points), "CSV")
    window._refresh()
    assert window.preview.canvas.points == tuple(points)
    changes = []
    panel.waypoints_changed.connect(
        lambda _message: changes.append((panel.waypoints, window.preview.canvas.points))
    )
    item = table.item(1, column)
    table.setCurrentItem(item)
    table.editItem(item)
    QApplication.processEvents()
    editor = next(w for w in table.viewport().findChildren(QLineEdit) if w.isVisible())
    editor.selectAll()
    QTest.keyClick(editor, Qt.Key.Key_Backspace)
    if text:
        QTest.keyClicks(editor, text)
        if column == 1:
            points[1] = points[1]._replace(x=float(text))
        else:
            points[1] = points[1]._replace(calibration_tag_id=int(text))
    else:
        assert not changes and not editor.text()
    assert panel.waypoints == tuple(points)
    before = len(changes)
    getattr(panel, button).click()
    QApplication.processEvents()
    points.append(Waypoint(0., 0., 1., 0.))
    expected = tuple(points[i] for i in order)
    assert panel.waypoints == expected
    assert len(changes) == before + 1 and changes[-1] == (expected, expected)
    assert all(preview == draft for draft, preview in changes)
    assert window.preview.canvas.points == expected and not ros.calls
    assert table.currentRow() == selected and table.currentColumn() == 0
    assert [index.row() for index in table.selectionModel().selectedRows()] == [selected]
    assert not any(w.isVisible() for w in table.viewport().findChildren(QLineEdit))
    for row, point in enumerate(expected):
        assert table.item(row, 0).text() == str(row + 1)
        assert table.item(row, 1).text() == f"{point.x:+.2f}"
        assert table.item(row, 7).text() == str(point.calibration_tag_id)
        assert tuple(table.item(row, c).checkState() == Qt.CheckState.Checked for c in (5, 6, 8)) == (
            point.is_inspection, point.is_calibration, point.continue_window,
        )


@pytest.fixture
def panel():
    """复用 Qt 应用但独立创建面板，确保每个用例结束后释放控件。"""
    application = QApplication.instance() or QApplication([])
    apply_theme(application)
    widget = WaypointPanel()
    widget.resize(610, 680)
    widget.show()
    application.processEvents()
    yield widget
    widget.close()
    widget.deleteLater()
    application.sendPostedEvents(None, QEvent.Type.DeferredDelete)


def _toggle_checkbox(panel: WaypointPanel, row: int, column: int) -> None:
    """真实点击表格复选框指示器，验证 GUI 到具名字段的更新路径。"""
    rectangle = panel.table.visualItemRect(panel.table.item(row, column))
    QTest.mouseClick(
        panel.table.viewport(), Qt.MouseButton.LeftButton,
        pos=QPoint(rectangle.left() + 10, rectangle.center().y()),
    )
    QApplication.processEvents()


def test_new_points_are_ordinary_and_flags_can_be_combined(panel: WaypointPanel) -> None:
    """巡检、校准、沿窗分别可选；勾选旧行不改变下一新点的默认类型。"""
    panel.add_button.click()
    assert panel.table.columnCount() == 9
    assert panel.table.horizontalHeaderItem(0).text() == "序号"
    assert panel.table.horizontalHeaderItem(8).text() == "沿窗"
    assert panel.table.item(0, 0).text() == "1"
    assert "待执行" in panel.table.item(0, 0).toolTip()
    assert panel.waypoints == (Waypoint(0.0, 0.0, 1.0, 0.0),)
    ordinary_color = panel.table.item(0, 0).foreground().color()
    _toggle_checkbox(panel, 0, 5)
    assert panel.waypoints[0].is_inspection
    assert not panel.waypoints[0].is_calibration
    inspection_color = panel.table.item(0, 0).foreground().color()
    assert inspection_color == ordinary_color
    _toggle_checkbox(panel, 0, 6)
    _toggle_checkbox(panel, 0, 8)
    assert panel.waypoints[0][4:] == (True, True, 0, True)
    assert panel.table.item(0, 0).foreground().color() == ordinary_color
    assert "巡检 + 校准" in panel.table.item(0, 0).toolTip()
    _toggle_checkbox(panel, 0, 5)
    assert panel.waypoints[0][4:] == (False, True, 0, True)
    panel.add_button.click()
    assert panel.waypoints[1][4:] == (False, False, 0, False)


def test_coordinate_and_tag_edits_preserve_record_type_and_other_attributes(
    panel: WaypointPanel,
) -> None:
    """坐标及大整数 ID 实时编辑不丢标志，非法整数文本不覆盖有效值。"""
    point = Waypoint(1.123456, 2.0, 3.0, 0.123456, True, True, 2**40, True)
    panel.replace_waypoints((point,), "测试")
    panel._edit_waypoint(0, 1, 9.87)
    panel._edit_waypoint(0, 4, 45.6)
    assert isinstance(panel.waypoints[0], Waypoint)
    assert panel.waypoints[0].x == 9.87
    assert math.isclose(panel.waypoints[0].yaw, math.radians(45.6))
    assert panel.waypoints[0][4:] == point[4:]
    item = panel.table.item(0, 7)
    panel.table.setCurrentItem(item)
    panel.table.editItem(item)
    QApplication.processEvents()
    editor = next(
        control for control in panel.table.viewport().findChildren(QLineEdit)
        if control.isVisible()
    )
    assert editor.text() == str(point.calibration_tag_id)
    editor.selectAll()
    QTest.keyClicks(editor, "-")
    assert editor.text() == str(point.calibration_tag_id)
    QTest.keyClick(editor, Qt.Key.Key_Backspace)
    assert not editor.hasAcceptableInput()
    assert panel.waypoints[0].calibration_tag_id == point.calibration_tag_id
    QTest.keyClicks(editor, "7")
    assert panel.waypoints[0].calibration_tag_id == 7
    QTest.keyClick(editor, Qt.Key.Key_Return)
    QApplication.processEvents()
    assert panel.waypoints[0][4:] == (True, True, 7, True)
    panel._refresh_table(0)
    assert panel.table.item(0, 7).text() == "7"
    assert panel.table.item(0, 8).checkState() == Qt.CheckState.Checked


def test_refresh_move_import_export_and_send_keep_all_attributes(
    panel: WaypointPanel, tmp_path: Path,
) -> None:
    """刷新、排序、增删、导入导出及发送副本均完整保留追加字段。"""
    points = (
        Waypoint(1.0, 2.0, 3.0, 0.0, True, True, 42, False),
        Waypoint(4.0, 5.0, 6.0, 0.0, False, True, 7, True),
    )
    panel.replace_waypoints(points, "测试")
    changes = []
    panel.waypoints_changed.connect(changes.append)
    panel._refresh_table(1)
    assert not changes
    panel.up_button.click()
    assert panel.waypoints == points[::-1]
    panel._append_waypoint((7.0, 8.0, 9.0, 0.0))
    assert panel.waypoints[-1] == Waypoint(7.0, 8.0, 9.0, 0.0)
    panel.remove_button.click()
    assert panel.waypoints == points[::-1]
    destination = save_waypoint_file(tmp_path / "panel.csv", panel.waypoints)
    panel.clear_waypoints()
    panel.replace_waypoints(load_waypoint_file(destination), "CSV")
    assert panel.waypoints == points[::-1]
    sent = []
    panel.send_requested.connect(lambda *arguments: sent.append(arguments))
    panel.send_button.click()
    assert sent[0][0] == points[::-1]
    assert all(isinstance(point, Waypoint) for point in sent[0][0])
    assert len(changes) == 5


def test_availability_locks_new_attribute_controls_with_existing_editor(
    panel: WaypointPanel,
) -> None:
    """沿用表格编辑锁，任务执行时复选框和 Tag 编辑不能改写航点。"""
    panel.replace_waypoints((Waypoint(1.0, 2.0, 3.0, 0.0),), "测试")
    state = derive_availability(
        VehicleSnapshot(), ros_ready=False, busy=False, closing=False,
        environment_active=False, waypoint_count=1, waypoint_running=False,
    )
    panel.apply_availability(state)
    assert panel.table.isEnabled() and not panel.table.item(0, 5).flags() & Qt.ItemFlag.ItemIsUserCheckable
    panel._edit_waypoint_attribute(0, "is_calibration", True)
    panel._edit_waypoint_attribute(0, "calibration_tag_id", 42)
    assert panel.waypoints[0][4:] == (False, False, 0, False)
    panel.apply_availability(replace(state, waypoint_edit=True))
    _toggle_checkbox(panel, 0, 6)
    assert panel.waypoints[0].is_calibration


def test_calibration_status_and_failure_remain_visible_without_false_completion(panel: WaypointPanel) -> None:
    """直线校准与失败原因在真实布局可见；校准/降落/取消不冒充末点成功。"""
    panel.replace_waypoints((Waypoint(0.0, 0.0, 1.0, 0.0, is_calibration=True),), "测试")
    panel.set_result("任务执行中", running=True)
    snapshot = VehicleSnapshot(
        active_mode=FlightMode.WAYPOINT, waypoint_index=1, waypoint_count=1,
        calibration_active=True, calibration_job_id="job-42", calibration_detail="等待融合结果",
    )
    panel.update_progress(snapshot)
    QApplication.processEvents()
    assert panel.status_label.isVisible()
    assert panel.status_label.parentWidget().content_layout.indexOf(panel.status_label) >= 0
    assert "校准中" in panel.status_label.text() and "job-42" in panel.status_label.text()
    assert "等待融合结果" in panel.execution_card.toolTip()
    assert panel.completed_count == 0
    failure = replace(snapshot, active_mode=FlightMode.LAND, calibration_active=False,
                      calibration_detail="下视相机打开失败")
    panel.set_result("航点失败：下视相机打开失败，原地降落", running=False)
    panel.update_progress(failure)
    assert panel.status_label.isVisible() and "下视相机打开失败" in panel.status_label.text()
    assert panel.completed_count == 0
    panel.update_progress(replace(failure, active_mode=FlightMode.HOVER, calibration_detail=""))
    assert "下视相机打开失败" in panel.status_label.text()
    assert panel.completed_count == 0
    panel.complete_progress(1, 1)
    panel.update_progress(replace(snapshot, calibration_active=False))
    assert panel.completed_count == 1


def test_tag_details_share_edits_and_preserve_waypoint_indexes(panel: WaypointPanel) -> None:
    """子行复用表头和 ID，编辑锁、撤销、重排与替换都不应串行。"""
    first = Waypoint(0., 1., 2., 0., False, True, 7)
    points = (first, first._replace(x=3.))
    panel.replace_waypoints(points, "测试")
    table = panel.table
    for row in range(2):
        QTest.mouseClick(table.viewport(), Qt.LeftButton, pos=table.visualItemRect(table.item(row, 7)).center())
        QApplication.processEvents()
        assert table.currentRow() == row
        assert table.rowHeight(row) > table.verticalHeader().defaultSectionSize()
    assert table.rowCount() == len(points)

    def edit(row, field):
        rect = table._fields(row)[field]
        if field < 4:
            assert rect.center().x() == table.visualItemRect(table.item(row, field + 1)).center().x()
        QTest.mouseDClick(table.viewport(), Qt.LeftButton, pos=rect.center())
        QApplication.processEvents()
        return table._editor

    for key, text in enumerate(("0.125", "-3", "0", "90", "0.15")):
        editor = edit(0, key)
        QTest.keyClicks(editor, text)
        QTest.keyClick(editor, Qt.Key_Return)
    tag = RouteTag(.125, -3., 0., 90., .15)
    assert panel.route.tags == {7: tag}
    editor = edit(1, 4)
    assert editor.text() == "0.15"
    QTest.keyClicks(editor, "0.22")
    QTest.keyClick(editor, Qt.Key_Escape)
    editor = edit(0, 2)
    QTest.keyClicks(editor, "9")
    table.set_editable(False)
    assert edit(0, 0) is None
    assert panel.route.tags == {7: tag}
    assert panel.waypoints == points
    table.set_editable(True)
    table.selectRow(0)
    panel._move_selected(1)
    assert panel.waypoints == points[::-1] and panel.route.tags == {7: tag}
    panel.replace_waypoints(points, "旧文件")
    assert panel.route.tags == {} and not table._expanded
