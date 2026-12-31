"""冻结 ground_station 任务交接的可见顺序，只使用内存替身和离屏控件。"""

from copy import copy
from dataclasses import replace
from uuid import UUID

import pytest

from ground_station_core.models import CommandResult
from ground_station_core.process_manager import CleanupReport
from ground_station_core.ros_controller import GroundStationRosController
from ground_station_core.upstream.mapping import parse_command
from ground_station_core.waypoint_io import RouteTag, Waypoint
from tests.support.qt import _close_window, _operational_snapshot


def _command(number):
    data = {"commandNo": number, "clientNo": "UAV01001", "id": str(UUID(int=int(number)))}
    if number == "02":
        data["taskPoints"] = [dict(index=11, x=1, y=2, z=1, forwardAngle=0, cameraAngle=0, photoNo="A")]
    return parse_command(data, "UAV01001")


@pytest.fixture
def station(make_window):
    """使用硬件模式的确认路径，所有 I/O 均由本地替身记录。"""
    window, ros = make_window(_operational_snapshot(armed=False))
    window._timer.stop()
    window._environment_active = True
    window._connection_mode = "hardware"
    window._confirm_action = lambda *args, **kwargs: True
    try:
        yield window, ros, window._upstream
    finally:
        _close_window(window)


def _state(window):
    """在用户确认和 I/O 均可能重入的位置记录同一组状态。"""
    seq = window._upstream_sequence
    return (
        seq.phase if seq else None, seq.ticket if seq else None,
        tuple(sorted(window._pending_commands)), window._waypoint_running,
        window._active_waypoint_ticket, window.waypoints.import_button.isEnabled(),
    )


@pytest.fixture
def granted(station):
    """用真实后端的内存队列复核界面的授权，不启动 ROS。"""
    window, ros, service = station
    ros.connection_generation = 3
    ros.lease_generation = 41
    ros.current_snapshot = replace(ros.current_snapshot, lease_generation=41)
    backend = GroundStationRosController(source_id=ros.source_id)
    backend.snapshot = ros.snapshot
    backend.command_context = ros.command_context
    for name in ("request_takeoff", "request_waypoints", "request_land", "request_clear_abnormal"):
        setattr(ros, name, getattr(backend, name))
    return window, ros, service, backend._command_queue


@pytest.mark.parametrize("mode", ["hardware", "simulation"])
@pytest.mark.parametrize("change", ["none", "after_takeoff", "after_waypoints", "reconnect", "client", "session"])
def test_inspection_never_renews_the_grant_between_steps(granted, mode, change):
    """03 的可靠终态仍须展示，但它没有授权新客户端、重连或同名重获后的下一步。"""
    window, ros, service, queue = granted
    window._connection_mode = mode
    for number in ("02", "03"):
        window._handle_upstream_command(replace(_command(number), flight_type=int(mode == "simulation")))
    submitted = [queue.get_nowait()]
    assert submitted[0].name == "takeoff"
    for ticket, operation in enumerate(("takeoff", "waypoints"), 1):
        if change == f"after_{operation}":
            ros.lease_generation = 42
        if change == "reconnect":
            ros.connection_generation += 1
        if change == "client":
            window._workflow.source.client = copy(ros)
        if change == "session":
            ros.id = "another-simulation"
        window._ros.current_snapshot = replace(_operational_snapshot(armed=True), lease_generation=ros.lease_generation)
        result = CommandResult(ticket, ticket, operation, True, "原票完成", source_id=ros.source_id, lease_generation=41)
        ros.results.append(result)
        window._refresh()
        assert ("result", result) in service.calls
        if change in (f"after_{operation}", "reconnect", "client", "session"):
            window._refresh()
            assert queue.empty()
            assert window._upstream_sequence is None and not window._pending_commands
            assert [name for name, _ in service.calls].count("failure") == 1
            assert window._land() == ticket + 1
            manual = queue.get_nowait()
            assert manual.name == "land"
            assert manual.lease_generation == ros.lease_generation
            return
        submitted.append(queue.get_nowait())
    assert [(item.name, item.connection_generation, item.lease_generation) for item in submitted] == [
        ("takeoff", 3, 41), ("waypoints", 3, 41), ("land", 3, 41),
    ]


def test_inspection_cannot_borrow_authority_gained_during_refresh(granted):
    """03 接收后刷新界面时发生交接，不能把相同来源的新租约当作原确认。"""
    window, ros, service, queue = granted
    window._handle_upstream_command(_command("02"))
    refresh = window._refresh

    def reacquire(**options):
        ros.lease_generation += 1
        refresh(**options)

    window._refresh = reacquire
    window._handle_upstream_command(_command("03"))
    assert queue.empty() and window._upstream_sequence is None
    assert [name for name, _ in service.calls].count("failure") == 1


@pytest.mark.parametrize("change", ["none", "before_land", "before_clear"])
def test_simulated_abnormal_return_keeps_one_grant_through_clear(granted, change):
    """仿真返航、降落与入库清除属于同一轮，原降落成功也不能用新授权清异常。"""
    window, ros, service, queue = granted
    service.connected = True
    window._connection_mode = "simulation"
    ros.current_snapshot = replace(_operational_snapshot(armed=True), lease_generation=41, vehicle_abnormal=True)
    window._refresh()
    submitted = [queue.get_nowait()]
    for ticket, operation, next_step in ((1, "waypoints", "land"), (2, "land", "clear")):
        if change == f"before_{next_step}":
            ros.lease_generation = 42
        ros.current_snapshot = replace(
            _operational_snapshot(armed=operation != "land"), lease_generation=ros.lease_generation, vehicle_abnormal=True,
        )
        ros.results.append(CommandResult(
            ticket, ticket, operation, True, "完成", source_id=ros.source_id, lease_generation=41,
        ))
        window._refresh()
        if change == f"before_{next_step}":
            window._refresh()
            assert queue.empty() and window._upstream_sequence is None
            return
        submitted.append(queue.get_nowait())
    assert [(item.name, item.connection_generation, item.lease_generation) for item in submitted] == [
        ("waypoints", 3, 41), ("land", 3, 41), ("clear_abnormal", 3, 41),
    ]


@pytest.mark.parametrize("change", ["new_grant", "superseded", "unconfirmed"])
def test_inspection_cannot_change_grant_before_takeoff_prompt(granted, change):
    """03 已经接手任务，界面锁定和待机通知也不能让它借到新的起飞授权。"""
    window, ros, service, queue = granted
    window._handle_upstream_command(_command("02"))
    if change == "unconfirmed":
        ros.lease_generation = 0
        ros.current_snapshot = replace(ros.current_snapshot, lease_generation=0)

    def handover():
        if change == "superseded":
            window._abort_upstream_sequence("已接管")
        ros.lease_generation = 42
        ros.current_snapshot = replace(ros.current_snapshot, lease_generation=42)

    service.block_standby = handover
    window._handle_upstream_command(_command("03"))
    assert queue.empty() and window._upstream_sequence is None
    assert [name for name, _ in service.calls].count("failure") == 1


@pytest.mark.parametrize("entry", ["emergency", "already_landed"])
def test_simulated_hangar_check_cannot_refresh_the_grant(granted, entry):
    """紧急 LAND 和库内直接清除也须在机库判定之后继续使用原授权。"""
    window, ros, service, queue = granted
    window._connection_mode = "simulation"
    service.connected = True
    if entry == "emergency":
        ros.current_snapshot = replace(_operational_snapshot(armed=True), lease_generation=41)
        window._handle_upstream_command(replace(_command("07"), flight_type=1))
        assert queue.get_nowait().name == "land"
        ros.current_snapshot = replace(ros.current_snapshot, vehicle_abnormal=True)
        window._refresh()
        ros.results.append(CommandResult(1, 1, "land", True, "完成", source_id=ros.source_id, lease_generation=41))

    def handover(snapshot):
        ros.lease_generation = 42
        ros.current_snapshot = replace(snapshot, lease_generation=42)
        return True

    service.is_in_hangar = handover
    ros.current_snapshot = replace(_operational_snapshot(armed=False), lease_generation=41, vehicle_abnormal=True)
    for _ in range(3):
        window._refresh()
    assert ros.lease_generation == 42
    assert queue.empty() and window._upstream_sequence is None


@pytest.mark.parametrize("inspection", [False, True], ids=["manual", "inspection"])
@pytest.mark.parametrize("end", ["cleanup", "offline-first", "setup-failed"])
def test_session_exit_releases_only_old_local_tickets(station, inspection, end):
    """G5：手动与巡检分别先掉线、先清理、环境失败，重连后只追踪新票。"""
    window, ros, service = station
    if inspection:
        window._handle_upstream_command(_command("02"))
        window._handle_upstream_command(_command("03"))
        ros.results.append(CommandResult(1, 1, "takeoff", True, "起飞完成"))
    else:
        window.waypoints.replace_waypoints((Waypoint(1., 2., 1., 0.),), "人工草稿")
    ros.current_snapshot = _operational_snapshot(armed=True)
    window._refresh()
    if not inspection:
        window._send_waypoints(window.waypoints.waypoints)
    ticket = window._active_waypoint_ticket
    assert ticket == (2 if inspection else 1)
    ros.results.append(CommandResult(ticket, ticket, "waypoints", True, "执行中", False))
    window._refresh()
    assert window._waypoint_running and window._pending_commands == {"waypoints"}
    if end == "offline-first":
        ros.current_snapshot = replace(ros.current_snapshot, onboard_available=False, connected=False)
        window._refresh()
        if not inspection:
            assert window._waypoint_running
    if end == "setup-failed":
        window._on_environment_done(False, "连接中断")
    else:
        window._on_cleanup_done(CleanupReport())
    assert window._last_result_sequence == ticket
    assert not window._pending_commands and not window._waypoint_running
    assert window._active_waypoint_ticket is None and window._upstream_sequence is None
    assert window.waypoints._progress_ticket is None
    archived = [entry.message for entry in ros.event_log.snapshot()
                if "结果未知" in entry.message and f"ticket={ticket}" in entry.message]
    assert len(archived) == 1 and "waypoints" in archived[0] and ros.source_id in archived[0]
    assert len([name for name, _ in service.calls if name == "failure"]) == int(inspection)
    assert all(name != "land" for name, _ in ros.calls)

    ros.current_snapshot = _operational_snapshot(armed=True)
    window._workflow.setup_started("hardware")
    window._on_environment_done(True, "已重连")
    assert window.waypoints.import_button.isEnabled() and window.waypoints.send_button.isEnabled()
    current = window._send_waypoints(window.waypoints.waypoints)
    assert current == ticket + 1
    ros.results.append(CommandResult(ticket + 1, ticket, "waypoints", True, "旧票完成"))
    window._refresh()
    assert window._active_waypoint_ticket == current and window._waypoint_running
    assert window.waypoints._progress_ticket == current
    ros.results.append(CommandResult(ticket + 2, current, "waypoints", True, "新票完成"))
    window._refresh()
    assert not window._pending_commands and not window._waypoint_running
    assert len([name for name, _ in service.calls if name == "failure"]) == int(inspection)


@pytest.mark.parametrize("end", ["known-before-cleanup", "late", "switch"])
def test_land_at_session_boundary_prefers_known_terminal_and_discards_late_banner(station, end):
    """已有终态先消费，未决票只清本地。迟到结果不能盖掉新会话的提示。"""
    window, ros, _ = station
    ros.current_snapshot = _operational_snapshot(armed=True)
    window._refresh()
    assert window._land() == 1
    result = CommandResult(1, 1, "land", False, "旧票拒绝")
    if end == "known-before-cleanup":
        ros.results.append(result)
    if end == "switch":
        window._workflow.setup_started("simulation")
        window._on_environment_done(True, "环境已切换")
    else:
        window._on_cleanup_done(CleanupReport())
    assert not window._pending_commands
    unknown = [entry.message for entry in ros.event_log.snapshot() if "land 结果未知" in entry.message]
    assert len(unknown) == int(end != "known-before-cleanup")
    if end != "known-before-cleanup":
        ros.results.append(result)
    window._refresh()
    assert window._last_result_sequence == 1
    assert "旧票拒绝" not in window.activity_banner.message_label.text()
    assert ros.calls == [("land", None)]


def test_inspection_submission_and_feedback_order(station):
    """只以可靠票据推进，重入时不重复下发，人工 LAND 重绑后旧票不能结束组合。"""
    window, ros, service = station
    confirmations = []

    def confirm(title, body, **kwargs):
        before = _state(window)
        window._refresh()
        assert before == _state(window)
        confirmations.append((title, kwargs["auto_execute"], before))
        return True

    window._confirm_action = confirm
    window._handle_upstream_command(_command("02"))
    route = window.workspace.execution.route
    assert route.point_indexes == (11, 0, 0)
    window._handle_upstream_command(_command("03"))
    assert _state(window) == ("takeoff", 1, ("takeoff",), False, None, False)
    plan = window._upstream_sequence.plan
    assert (plan.coordinate_frame, plan.origin.client_no, plan.origin.flight_type) == ("odom", "UAV01001", 0)
    assert (plan.staged_command_id, plan.command_id) == (_command("02").command_id, _command("03").command_id)
    assert not plan.route_tags
    ros.results.append(CommandResult(1, 1, "takeoff", True, "到达"))
    window._refresh()
    assert _state(window) == ("waypoints_pending", None, (), False, None, False)
    ros.current_snapshot = _operational_snapshot(armed=True)
    window._refresh()
    assert _state(window) == ("waypoints", 2, ("waypoints",), True, 2, False)
    assert ros.calls[-1][1][0] == route.waypoints
    assert ros.calls[-1][1][4] == ("A", "", "")
    ros.results.append(CommandResult(2, 2, "waypoints", True, "推进", final=False))
    window._refresh()
    assert _state(window) == ("waypoints", 2, ("waypoints",), True, 2, False)
    ros.results.append(CommandResult(3, 2, "waypoints", True, "完成"))
    window._refresh()
    assert _state(window) == ("land", 3, ("land",), False, None, False)
    window._land()
    assert _state(window) == ("land", 4, ("land",), False, None, False)
    ros.results.append(CommandResult(4, 3, "land", False, "旧票"))
    window._refresh()
    # G9：旧票的拒绝不能解锁重发后尚未终结的新票。
    assert _state(window) == ("land", 4, ("land",), False, None, False)
    ros.current_snapshot = _operational_snapshot(armed=False)
    ros.results.append(CommandResult(5, 4, "land", True, "落地"))
    window._refresh()
    assert _state(window) == ("standby", None, (), False, None, False)
    assert window._upstream_route_error == "本轮巡检已结束"
    assert [name for name, _ in ros.calls] == ["takeoff", "waypoints", "land", "land"]
    assert confirmations == [
        ("确认起飞", True, ("takeoff", None, (), False, None, False)),
        ("确认执行航点任务", True, ("waypoints_submitting", None, (), False, None, False)),
        ("确认降落", True, ("land_submitting", None, (), False, None, False)),
        ("确认降落", False, ("land", 3, ("land",), False, None, False)),
    ]
    assert [name for name, _ in service.calls if name not in {"vehicle", "start"}] == [
        "standby_block", "staged", "standby_block", "result", "mission",
        "result", "result", "landing", "landing", "result", "result",
    ]


@pytest.mark.parametrize("number", ["06", "07"])
def test_upstream_land_takeover_preserves_the_new_pending_ticket(station, number):
    """G9：巡检已在等 LAND 时，终结旧巡检不能释放刚下发的接管票。"""
    window, ros, service = station
    window._handle_upstream_command(_command("02"))
    window._handle_upstream_command(_command("03"))
    ros.current_snapshot = _operational_snapshot(armed=True)
    ros.results.append(CommandResult(1, 1, "takeoff", True, "起飞完成"))
    window._refresh()
    ros.results.append(CommandResult(2, 2, "waypoints", True, "航点完成"))
    window._refresh()
    assert window._task.pending_tickets == (3,)
    window._handle_upstream_command(_command(number))
    assert [name for name, _ in ros.calls] == ["takeoff", "waypoints", "land", "land"]
    assert window._task.pending_tickets == (4,)
    ros.results.append(CommandResult(3, 3, "land", False, "旧票取消"))
    window._refresh()
    assert window._pending_commands == {"land"} and window._task.pending_tickets == (4,)
    ros.results.append(CommandResult(4, 4, "land", False, "本票拒绝"))
    window._refresh()
    assert not window._pending_commands and not window._task.pending_tickets
    assert len([name for name, _ in service.calls if name == "failure"]) == 1


def test_feedback_consumed_before_report_and_interruption_after_report(station):
    """上报 0D 时仍能诊断旧票，异常也只释放一次；后续掉线不再认领。"""
    window, ros, service = station
    window._handle_upstream_command(_command("02"))
    execute = _command("03")
    window._handle_upstream_command(execute)
    ros.current_snapshot = _operational_snapshot(armed=True)
    ros.results.append(CommandResult(1, 1, "takeoff", True, "到达"))
    window._refresh()
    reports = []

    def reject(command, summary, *, interrupt):
        reports.append((command.command_id, summary, interrupt, _state(window), window._upstream_route_error))
        raise RuntimeError("离线")

    service.report_inspection_failure = reject
    ros.current_snapshot = replace(ros.current_snapshot, control_authority=False)
    window._refresh()
    ros.current_snapshot = replace(ros.current_snapshot, connected=False)
    window._refresh()
    assert reports == [(execute.command_id, "控制权丢失", True,
                        ("waypoints", 2, ("waypoints",), True, 2, False), "本轮巡检已结束")]
    assert _state(window)[:5] == (None, None, (), False, None)
    assert service.calls.count(("standby_release", None)) == 1
    assert [name for name, _ in ros.calls] == ["takeoff", "waypoints"]


def test_local_inspection_rechecks_route_tags_at_submission(station, monkeypatch):
    """03 无 02 时保留活动航线 Tag，航点确认中若表发生变化必须中止。"""
    window, ros, service = station
    point = Waypoint(1, 2, 1, 0, is_calibration=True, calibration_tag_id=7)
    tags = {7: RouteTag(1, 2, 0, 0, 0.2)}
    window.waypoints.replace_waypoints((point,), "带标记", tags=tags)
    approvals = []

    def confirm(title, body, **kwargs):
        approvals.append(title)
        if title == "确认执行航点任务":
            assert "1 个 Tag" in body
            window.waypoints.table.tags[7] = RouteTag(3, 4, 0, 0, 0.2)
        return True

    def unexpected(*args, **kwargs):
        pytest.fail("修改后的 Tag 表不得发送")

    monkeypatch.setattr(ros, "request_waypoints", unexpected)
    window._confirm_action = confirm
    window._handle_upstream_command(_command("03"))
    plan = window._upstream_sequence.plan
    assert plan.staged_command_id is None
    frozen_tags = tuple(tags.items())
    assert plan.route_tags == frozen_tags
    ros.current_snapshot = _operational_snapshot(armed=True)
    ros.results.append(CommandResult(1, 1, "takeoff", True, "到达"))
    window._refresh()
    assert approvals == ["确认起飞", "确认执行航点任务"]
    assert plan.route_tags == frozen_tags
    assert [name for name, _ in ros.calls] == ["takeoff"]
    assert window._upstream_sequence is None
    assert [args for name, args in service.calls if name == "failure"] == [
        (_command("03").command_id, "巡检未完成", True),
    ]
