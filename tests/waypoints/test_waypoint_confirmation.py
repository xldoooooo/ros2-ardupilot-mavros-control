"""用 Qt 嵌套事件循环和控制器替身检验人工确认期间的航线一致性。"""

from dataclasses import replace
from threading import Thread

import pytest
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QMessageBox

from ground_station_core.models import CommandResult, FlightMode, WaypointTrackingController
from ground_station_core.upstream.mapping import parse_command
from tests.support.qt import _application, _close_window, _operational_snapshot, _window


def _route(offset):
    return parse_command({
        "clientNo": "UAV01001", "commandNo": "02", "type": 0,
        "taskPoints": [
            dict(index=i, x=i + offset, y=i, z=1.5, forwardAngle=90, cameraAngle=1495, photoNo=i)
            for i in range(1, 4)
        ],
    }, "UAV01001")


@pytest.fixture
def manual_window():
    """仅借用硬件模式的确认交互，不创建 ROS 连接。"""
    window, ros = _window(_operational_snapshot(armed=True))
    try:
        window._timer.stop()
        window._auto_connect_timer.stop()
        window._connection_mode = "hardware"
        window._environment_active = True
        window._handle_upstream_command(_route(0))
        assert window.waypoints.send_button.isEnabled()
        yield window, ros
    finally:
        _close_window(window)


def test_manual_route_frozen_from_warning_through_receipt(manual_window, monkeypatch):
    """每一道真实弹框都接收一次跨线程 02，检查回执后表格、画布与请求。"""
    window, ros = manual_window
    panel = window.waypoints
    panel.tracking_combo.setCurrentIndex(WaypointTrackingController.POSITION_PD_DOB.value)
    original = panel.waypoints
    staged = window.workspace.execution.route
    observations = []
    message_box = window._message_box

    def create_dialog(title, *args, **kwargs):
        dialog = message_box(title, *args, **kwargs)

        def during_modal():
            try:
                worker = Thread(target=window._bridge.upstream_command.emit, args=(_route(20),))
                worker.start()
                worker.join()
                _application().processEvents()
                window._refresh()
                panel.clear_button.click()
                observations.append((
                    title, panel.waypoints, window.preview.canvas.points,
                    panel.import_button.isEnabled(), panel.send_button.isEnabled(),
                    window.operations.hover_button.isEnabled(), window.operations.land_button.isEnabled(),
                ))
            finally:
                dialog.button(QMessageBox.StandardButton.Yes).click()

        QTimer.singleShot(0, during_modal)
        return dialog

    monkeypatch.setattr(window, "_message_box", create_dialog)
    panel.send_button.click()
    assert observations == [
        (title, original, original, False, False, True, True)
        for title in ("实验组合警告", "确认执行航点任务")
    ]
    # 每次 02 拒绝还会产生一条带相同原因的 0D 巡检回执，分别核对两条路径。
    rejections = [
        e.message for e in window._events.snapshot()
        if e.source == "upstream" and e.message.startswith("拒绝上位机命令 02")
    ]
    assert len(rejections) == 2 and all("正在人工确认航点" in message for message in rejections)
    assert [args for name, args in window._upstream.calls if name == "failure"] == [
        ("", "航线未被接受", False),
        ("", "航线未被接受", False),
        ("", "地面站手动接管", True),
    ]
    assert window.workspace.execution.route is staged
    assert [args[0] for name, args in ros.calls if name == "waypoints"] == [original]
    ros.current_snapshot = replace(
        ros.current_snapshot, active_mode=FlightMode.WAYPOINT,
        active_command_sequence=1, waypoint_count=3, waypoint_index=1,
    )
    ros.results.append(CommandResult(1, 1, "waypoints", True, "正在执行", False))
    window._refresh()
    assert panel.waypoints == window.preview.canvas.points == original
    assert window.preview.canvas.current == 0 and "目标 1/3" in panel.execution_card.toolTip()


@pytest.mark.parametrize("change", [
    "cancel", "authority", "lease", "domain", "mode", "frame", "map",
    "navigation", "setpoint", "configuration", "locked", "edit", "takeover",
])
def test_manual_submission_rechecks_even_before_next_refresh(manual_window, change):
    """模拟最后一次刷新与确认返回之间的变化，失效后允许重收、重新确认。"""
    window, ros = manual_window
    panel = window.waypoints
    original = ros.current_snapshot
    generator = panel.reference_combo.currentIndex()

    def confirm(*_args, **_kwargs):
        if change == "cancel":
            return False
        if change == "domain":
            ros.domain_id = 231
        elif change == "mode":
            window._connection_mode = "simulation"
        elif change == "configuration":
            panel.reference_combo.setCurrentIndex(0)
        elif change == "edit":
            panel.replace_waypoints(_route(20).waypoints, "本地替换")
        elif change == "takeover":
            window._hover()
        else:
            fields = {
                "authority": dict(control_authority=False),
                "lease": dict(lease_owner="other"),
                "frame": dict(navigation_frame="map"),
                "map": dict(navigation_map="another"),
                "navigation": dict(navigation_ready=False),
                "setpoint": dict(setpoint_conflict=True),
                "locked": dict(waypoint_configuration_locked=True),
            }
            ros.current_snapshot = replace(original, **fields[change])
        return True

    window._confirm_action = confirm
    panel.send_button.click()
    assert [name for name, _ in ros.calls] == (["hover"] if change == "takeover" else [])
    if change != "cancel":
        assert any("已取消航点提交" in event.message for event in window._events.snapshot())
    assert not window._waypoint_running and panel.import_button.isEnabled()
    window._connection_mode = "hardware"
    ros.current_snapshot = original
    panel.reference_combo.setCurrentIndex(generator)
    window._handle_upstream_command(_route(20))
    assert [point.x for point in panel.waypoints] == [21, 22, 23]
    window._confirm_action = lambda *_args, **_kwargs: True
    panel.send_button.click()
    assert ros.calls[-1][0] == "waypoints" and ros.calls[-1][1][0] == panel.waypoints


def test_transient_authority_loss_closes_first_warning(manual_window):
    """第一道警告时失权又恢复也不能进入下一道确认。"""
    window, ros = manual_window
    window.waypoints.tracking_combo.setCurrentIndex(WaypointTrackingController.POSITION_PD_DOB.value)
    original = ros.current_snapshot
    confirmations = []

    def confirm(title, *_args, **_kwargs):
        confirmations.append(title)
        ros.current_snapshot = replace(original, control_authority=False)
        window._refresh()
        ros.current_snapshot = original
        window._refresh()
        return True

    window._confirm_action = confirm
    window.waypoints.send_button.click()
    assert confirmations == ["实验组合警告"] and not ros.calls
    assert window.waypoints.send_button.isEnabled()


def test_emergency_land_interrupts_manual_dialog(manual_window):
    """紧急降落进入自己的倒计时，旧确认关闭后不得续发。"""
    window, ros = manual_window
    window._UPSTREAM_COUNTDOWN_SECONDS = 0.1
    observed = []

    def emergency():
        dialog = _application().activeModalWidget()
        try:
            window._handle_upstream_command(parse_command(
                {"clientNo": "UAV01001", "commandNo": "07"}, "UAV01001"
            ))
            observed.append(dialog.isVisible())
        finally:
            if dialog.isVisible():
                dialog.reject()

    QTimer.singleShot(0, emergency)
    window.waypoints.send_button.click()
    assert observed == [False] and ros.calls == [("land", None)]
    assert window._upstream_sequence.kind == "emergency"
    assert window.operations.land_button.isEnabled()


@pytest.mark.parametrize("changed_state", [
    dict(control_authority=False),
    dict(waypoint_configuration_locked=True),
])
def test_simulation_fast_path_checks_current_snapshot(manual_window, changed_state):
    """仿真免弹框时，按钮刷新后才发生的失权或机载锁变更也不能漏过。"""
    window, ros = manual_window
    window._connection_mode = "simulation"
    window._refresh()
    assert window.waypoints.send_button.isEnabled()
    ros.current_snapshot = replace(ros.current_snapshot, **changed_state)
    window.waypoints.send_button.click()
    assert not ros.calls and not window._waypoint_running
    assert any("已取消航点提交" in event.message for event in window._events.snapshot())


def test_hardware_route_sends_confirmed_tags_only(manual_window, monkeypatch):
    """导入、取消和不完整参数均不触发写入，确认后冻结本次参数。"""
    from ground_station_core.waypoint_io import RouteTag, Waypoint

    window, ros = manual_window
    panel = window.waypoints
    points = (Waypoint(0., 0., 1., 0., False, True, 4), Waypoint(1., 0., 1., 0., False, True, 6))
    tags = {4: RouteTag(0., 0., 0., 0., .15), 6: RouteTag(1., 0., 0., 90., .18)}
    sent = []
    monkeypatch.setattr(ros, "request_waypoints", lambda *args, **kwargs: sent.append((args, kwargs)) or 7)
    window._confirm_action = lambda *_args, **_kwargs: True
    panel.replace_waypoints(points, "不完整", tags={4: tags[4]})
    panel.send_button.click()
    assert not sent
    panel.replace_waypoints(points, "完整", tags=tags)
    window._confirm_action = lambda *_args, **_kwargs: False
    panel.send_button.click()
    assert not sent

    def confirm(title, body, **_kwargs):
        if title == "确认执行航点任务":
            assert "2 个 Tag" in body and "tag_pose.csv" in body
        return True

    window._confirm_action = confirm
    panel.send_button.click()
    assert len(sent) == 1
    assert sent[0][0][0] == points and sent[0][1]["route_tags"] == tags
    assert sent[0][1]["route_tags"] is not panel.table.tags


@pytest.mark.parametrize("simulation", [False, True])
def test_id_only_and_simulation_routes_do_not_write_cache(manual_window, simulation):
    """仅 ID 的旧表沿用缓存，仿真即使带完整几何也不访问飞机。"""
    from ground_station_core.waypoint_io import RouteTag, Waypoint

    window, ros = manual_window
    window._connection_mode = "simulation" if simulation else "hardware"
    window._confirm_action = lambda *_args, **_kwargs: True
    points = (Waypoint(0., 0., 1., 0., False, True, 0),)
    window.waypoints.replace_waypoints(points, "测试", tags={0: RouteTag(0., 0., 0., 0., .15)} if simulation else {})
    window.waypoints.send_button.click()
    assert [args[0] for name, args in ros.calls if name == "waypoints"] == [points]
