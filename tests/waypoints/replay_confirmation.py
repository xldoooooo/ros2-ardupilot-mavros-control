"""V5 人工确认、回票及编辑保护，使用内存队列和临时 CSV，不启动 ROS 通信线程。"""

from dataclasses import replace
from unittest.mock import patch

import pytest
from PySide6.QtCore import Qt

from ground_station_core.config import MAX_WAYPOINT_COUNT
from ground_station_core.models import CommandResult, FlightMode
from ground_station_core.qt_ui import main_window
from ground_station_core.ros_controller import GroundStationRosController
from ground_station_core.upstream.mapping import parse_command
from ground_station_core.waypoint_io import Waypoint, load_route_file
from tests.support.qt import _close_window, _operational_snapshot, _window, _window_factory


@pytest.fixture
def editor(tmp_path):
    """使用同一份可控快照，观察真实的请求编码、增量队列与终态索引。"""
    window, ros = _window(_operational_snapshot(armed=True), factory=_window_factory(tmp_path))
    try:
        window._timer.stop()
        window._environment_active = True
        window._connection_mode = "hardware"
        client = GroundStationRosController(source_id=ros.source_id)
        client.snapshot = ros.snapshot
        ros.request_waypoints = client.request_waypoints
        ros.results_after = client.results_after
        ros.wait_for_result = client.wait_for_result
        points = (Waypoint(1., 2., 1.15, 0.),)
        window.waypoints.replace_waypoints(points, "sample")
        window._refresh()
        assert window._availability.waypoint_send
        yield window, ros, client, points
    finally:
        _close_window(window)


@pytest.mark.parametrize("changed", [False, True], ids=["idle", "already-airborne"])
def test_g3_manual_takeoff_rechecks_after_confirmation(editor, changed):
    """确认期间已进入起飞模式时，不能再发一次起飞请求。"""
    window, ros, _, _ = editor
    ros.current_snapshot = _operational_snapshot(armed=False)
    window._refresh()
    assert window.operations.takeoff_button.isEnabled()
    observed = []

    def confirm(*args, **kwargs):
        if changed:
            ros.current_snapshot = replace(ros.current_snapshot, armed=True, active_mode=FlightMode.TAKEOFF)
            window._refresh()
        observed.append(window._availability.takeoff)
        return True

    window._confirm_action = confirm
    window.operations.takeoff_button.click()
    assert observed == [not changed]
    assert [name for name, _ in ros.calls] == ([] if changed else ["takeoff"])


@pytest.mark.parametrize("source", ["manual", "03"])
@pytest.mark.parametrize("switch", [False, True], ids=["same-frame", "odom-to-map"])
def test_g3_only_submit_confirmed_coordinates(editor, source, switch):
    """人工确认和 03 倒计时走不同路径，均不得把同一组数值从 odom 换成 map 提交。"""
    window, ros, client, points = editor
    prompts = []
    if source == "03":
        # 执行不含校准点的本地草稿，避免不支持 map 校准先于坐标核对拒绝请求。
        ros.current_snapshot = _operational_snapshot(armed=False)
        ros.request_takeoff = client.request_takeoff
        window._confirm_action = lambda *args, **kwargs: True
        command = parse_command({"clientNo": "UAV01001", "commandNo": "03", "type": 0}, "UAV01001")
        window._handle_upstream_command(command)
        takeoff = client._command_queue.get_nowait()
        assert takeoff.name == "takeoff"
        ros.current_snapshot = _operational_snapshot(armed=True)
        client._command_results.record(takeoff.ticket, "takeoff", True, "起飞完成")

    def confirm(title, text, **options):
        prompts.append(text)
        if switch:
            ros.current_snapshot = replace(ros.current_snapshot, navigation_frame="map", navigation_map="other")
        # 操作员只同意首轮 odom 意图，拒绝任何二次确认。
        return len(prompts) == 1

    window._confirm_action = confirm
    if source == "03":
        window._refresh()
    else:
        ticket = window._send_waypoints(points)
        assert (ticket is None) == switch
    assert prompts and "odom" in prompts[0]
    if switch:
        if not client._command_queue.empty():
            pytest.fail(f"坐标变更后未经重新确认便入队 {client._command_queue.get_nowait().argument}")
    else:
        sent = client._command_queue.get_nowait()
        assert sent.name == "waypoints" and sent.argument["coordinate_frame"] == "odom"
        assert client._command_queue.empty()


@pytest.mark.parametrize("later", [511, 512, 513])
def test_g7_current_ticket_closes_even_if_progress_evicts_terminal(editor, later):
    """跨越 512 条增量的边界后，索引仍能证明当前票据已结束。"""
    window, _, client, points = editor
    window._confirm_action = lambda *args, **kwargs: True
    ticket = window._send_waypoints(points)
    assert ticket is not None and window._waypoint_running
    client._command_results.record(ticket, "waypoints", True, "done", True, 1, 1)
    for i in range(later):
        client._command_results.record(100 + i, "motion", True, "update", False)
    assert client.wait_for_result(ticket, 0).final
    window._refresh()
    window._refresh()
    assert window._last_result_sequence == 1 + later
    assert not window._waypoint_running
    assert window._availability.waypoint_send


@pytest.fixture
def draft(tmp_path):
    """通过 V5 的编辑信号和内置预览检查本地草稿，不向机载发送任务。"""
    window, ros = _window(_operational_snapshot(armed=False), factory=_window_factory(tmp_path))
    try:
        window._timer.stop()
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()
        yield window, ros
    finally:
        _close_window(window)


def test_waypoint_limit_protects_both_inputs_and_recovers(draft) -> None:
    """手动和当前位置共用上限，刷新不解锁，删除后按当前姿态有效性恢复。"""
    window, ros = draft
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


@pytest.mark.parametrize("action", ["edit", "flags", "replace", "clear"])
def test_draft_changes_preserve_execution_feedback(draft, action):
    """编辑记录走 V5 的航点日志，不能顶掉执行区的校准信息、可靠失败及其原因。"""
    window, ros = draft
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
    elif action == "replace":
        panel.replace_waypoints(panel.waypoints, "CSV")
    else:
        panel.clear_waypoints()
    edits = [e.message for e in window.event_log.snapshot() if e.source == "waypoint-editor"]
    assert "添加" in edits[-2]
    assert {"edit": "修改", "flags": "修改", "replace": "导入", "clear": "清空"}[action] in edits[-1]
    assert panel.status_label.isVisible() and panel.status_label.text() == status
    ros.current_snapshot = replace(ros.current_snapshot, calibration_active=False, calibration_detail="")
    window._refresh()
    assert panel.status_label.isVisible() and panel.status_label.text() == "航点失败：相机离线"
    assert [name for name, _ in ros.calls] == ["waypoints"]


@pytest.mark.parametrize("suffix", ["", ".csv"])
def test_export_confirms_actual_csv_before_replacing(draft, tmp_path, monkeypatch, suffix):
    """取消或拒绝覆盖应保留原文件，只在确认最终 CSV 路径后写入。"""
    monkeypatch.setattr(main_window, "PROJECT_ROOT", tmp_path)
    window, ros = draft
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
