"""用 Qt 嵌套事件循环和控制器替身检验人工确认期间的航线一致性。"""

from copy import copy
from dataclasses import replace
from threading import Thread
from types import SimpleNamespace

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
        active_command_source_id=ros.source_id, active_command_lease_generation=ros.lease_generation,
        active_command_sequence=1, waypoint_count=3, waypoint_index=1,
    )
    ros.results.append(CommandResult(1, 1, "waypoints", True, "正在执行", False))
    window._refresh()
    assert panel.waypoints == window.preview.canvas.points == original
    assert window.preview.canvas.current == 0 and "目标 1/3" in panel.execution_card.toolTip()


@pytest.mark.parametrize("change", [
    "cancel", "authority", "lease", "domain", "mode", "frame", "map",
    "navigation", "setpoint", "configuration", "locked", "guard", "edit", "takeover",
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
                "guard": {"locked_motion_guard": 2},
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


@pytest.mark.parametrize(("first", "reason"), [
    (0, "连接会话已改变"), (1, "控制权已改变"), (2, "导航坐标系或地图已改变"),
    (3, "当前飞行任务已改变"), (4, "航点配置已改变"), (5, "当前飞行状态不允许发送航点"),
])
def test_nested_refresh_keeps_first_refusal_even_after_recovery(manual_window, first, reason):
    """同一帧多个条件同时失效，只显示首个原因。确认返回时恢复也不能再提交。"""
    window, ros = manual_window
    original = ros.current_snapshot
    prompts = []
    failures = [
        {}, {"lease_owner": "other"}, {"navigation_map": "other"},
        {"active_command_sequence": 91}, {"waypoint_configuration_locked": True},
        {"setpoint_conflict": True},
    ]

    def confirm(title, *_args, **_kwargs):
        prompts.append(title)
        if first == 0:
            ros.domain_id = 227
        ros.current_snapshot = replace(original, **{k: v for item in failures[first:] for k, v in item.items()})
        window._refresh()
        ros.domain_id = None
        ros.current_snapshot = original
        window._refresh()
        return True

    window._confirm_action = confirm
    assert window._send_waypoints(window.waypoints.waypoints) is None
    cancelled = [entry.message for entry in window.event_log.snapshot()
                 if entry.source == "waypoints" and entry.message.startswith("已取消航点提交")]
    assert cancelled == [f"已取消航点提交：{reason}，请重新核对后发送。"]
    assert prompts == ["确认执行航点任务"] and not ros.calls
    assert window._waypoint_confirmation is None and window.waypoints.send_button.isEnabled()


def test_each_manual_prompt_rechecks_once_without_countdown_deadline(manual_window, monkeypatch):
    """初次门控复用发送前快照，每道确认返回后各取一次新值，不按位姿变化或时长失效。"""
    window, ros = manual_window
    panel = window.waypoints
    panel.tracking_combo.setCurrentIndex(WaypointTrackingController.POSITION_PD_DOB.value)
    clock = SimpleNamespace(now=10.)
    monkeypatch.setattr("ground_station_core.qt_ui.main_window.time", SimpleNamespace(monotonic=lambda: clock.now))
    reads = []
    prompts = []

    def snapshot():
        reads.append(ros.current_snapshot.x)
        return ros.current_snapshot

    def confirm(title, *_args, **kwargs):
        prompts.append((title, len(reads), kwargs["critical"]))
        clock.now += 600.
        ros.current_snapshot = replace(
            ros.current_snapshot, x=float(len(prompts)), task_to_local=(0, 0, len(prompts), 0, 0, 0, 1),
        )
        return True

    ros.snapshot = snapshot
    window._confirm_action = confirm
    assert window._send_waypoints(panel.waypoints, refresh_after_queue=False) == 1
    assert prompts == [("实验组合警告", 1, True), ("确认执行航点任务", 2, True)]
    assert reads == [0., 1., 2.]
    assert window._waypoint_confirmation is None
    assert [name for name, _ in ros.calls] == ["waypoints"]


def test_identical_client_fields_do_not_resume_a_replaced_connection(manual_window):
    """相同 source_id、domain 与遥测值不能让另一个客户端承接旧确认。"""
    window, ros = manual_window

    def confirm(*_args, **_kwargs):
        window._workflow.source.client = copy(ros)
        return True

    window._confirm_action = confirm
    try:
        assert window._send_waypoints(window.waypoints.waypoints) is None
        assert not ros.calls and not window._ros.calls
        assert "连接会话已改变" in window.activity_banner.message_label.text()
    finally:
        window._workflow.source.client = ros


def test_initial_list_mismatch_wins_over_configuration_before_dialog(manual_window):
    """调用方的列表和控制器选项同时过期时，不得弹出任何确认。"""
    window, ros = manual_window
    window._confirm_action = lambda *_a, **_kw: pytest.fail("无效列表不应打开弹窗")
    assert window._send_waypoints(
        _route(20).waypoints, tracking_controller=WaypointTrackingController.POSITION_PD_DOB,
    ) is None
    assert "航点列表已改变" in window.activity_banner.message_label.text()
    assert not ros.calls and window._waypoint_confirmation is None


@pytest.mark.parametrize(("change", "error"), [
    ("tags_and_search", "航线或实机会话已变化，请重新核对"),
    ("search", "自动寻码选择已改变，请重新确认"),
    ("none", ""),
])
def test_manual_tags_are_rechecked_before_search_after_confirmation(manual_window, monkeypatch, change, error):
    """确认返回后先比较实机 Tag 表，再检查寻码选择。两者都有效才提交。"""
    from ground_station_core.config import TAG_SEARCH_PROTOCOL
    from ground_station_core.waypoint_io import RouteTag, Waypoint

    window, ros = manual_window
    panel = window.waypoints
    ros.current_snapshot = replace(ros.current_snapshot, tag_search_protocol=TAG_SEARCH_PROTOCOL)
    points = (Waypoint(0., 0., 1., 0., is_calibration=True, calibration_tag_id=4),)
    tags = {4: RouteTag(1., 2., 0., 0., .15)}
    panel.replace_waypoints(points, "带标记", tags=tags)
    panel.tag_search.setChecked(True)
    sent = []
    monkeypatch.setattr(ros, "request_waypoints", lambda *args, **kwargs: sent.append((args, kwargs)) or 7)

    def confirm(title, body, **_kwargs):
        assert title == "确认执行航点任务"
        assert "1 个 Tag" in body and "寻码" in body
        assert "运动保护：仅监测（不干预）" in body
        if change == "tags_and_search":
            panel.table.tags[4] = RouteTag(3., 4., 0., 0., .15)
        if change != "none":
            panel.tag_search.setChecked(False)
        return True

    window._confirm_action = confirm
    ticket = window._send_waypoints(points)
    if error:
        assert not sent and ticket is None
        assert window.activity_banner.message_label.text() == f"航点提交被拒绝：{error}"
    else:
        assert ticket == 7 and len(sent) == 1
        assert sent[0][0][0] == points
        assert sent[0][1] == {
            "route_tags": tags, "tag_search": True, "motion_guard": 0, "confirmed_navigation": ("odom", ""),
            "confirmed_generation": 1, "confirmed_lease_generation": 41,
        }
        assert not panel.tag_search.isChecked()
