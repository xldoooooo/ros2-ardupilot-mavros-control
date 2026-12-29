"""冻结 V5 任务交接的可见顺序，只使用内存替身和离屏控件。"""

from dataclasses import replace
from uuid import UUID

import pytest

from ground_station_core.models import CommandResult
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
    assert (plan.coordinate_frame, plan.client_no, plan.flight_type) == ("odom", "UAV01001", 0)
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
    # 原有待办按命令名移除，组合阶段另按票据认领。策略差异留给后续专项。
    assert _state(window) == ("land", 4, (), False, None, False)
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
