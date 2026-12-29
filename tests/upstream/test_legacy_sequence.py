"""旧窗口组合的行为基线。真实 Qt 刷新只连接内存替身，不发 ROS 或网络请求。"""

from dataclasses import FrozenInstanceError
from unittest.mock import Mock, call
from uuid import UUID

import pytest

from ground_station_core.models import CommandResult, FlightMode
from ground_station_core.upstream.mapping import parse_command
from tests.support.qt import _close_window, _operational_snapshot, _window, _window_factory


def _command(number, *, identified=True):
    """区分暂存、执行和抢占的业务编号。"""
    data = {"commandNo": number, "clientNo": "UAV01001"}
    if identified:
        data["id"] = str(UUID(int=int(number)))
    if number == "02":
        data["taskPoints"] = [
            {"index": 23, "x": 1, "y": 0, "z": 1, "forwardAngle": 0, "cameraAngle": 0, "photoNo": "pic-23"},
        ]
    return parse_command(data, "UAV01001")


@pytest.fixture
def legacy_window(tmp_path):
    """主动推进旧窗刷新，模拟实机门控，不启动任何后台流程。"""
    window, ros = _window(_operational_snapshot(armed=False), factory=_window_factory(tmp_path, legacy=True))
    window._timer.stop()
    window._environment_active = True
    window._connection_mode = "hardware"
    try:
        yield window, ros
    finally:
        _close_window(window)


@pytest.fixture
def staged(legacy_window):
    window, ros = legacy_window
    window._handle_upstream_command(_command("02"))
    assert window._inspection.current.command_id == _command("02").command_id
    assert not ros.calls
    return window, ros


@pytest.mark.parametrize("from_02", [True, False])
def test_legacy_execution_origin_without_optional_uuid(legacy_window, from_02):
    """旧工具可省略业务编号。无编号的 02 与直接执行编辑器草稿必须可辨。"""
    window, ros = legacy_window
    window._confirm_action = Mock(return_value=True)
    route = _command("02", identified=False)
    if from_02:
        window._handle_upstream_command(route)
    else:
        window.waypoints.replace_waypoints(route.waypoints, "本地草稿")
    window._handle_upstream_command(_command("03", identified=False))
    assert [name for name, _ in ros.calls] == ["takeoff"]
    plan = window._upstream_sequence.plan
    assert plan.command_id == ""
    assert plan.staged_command_id == ("" if from_02 else None)


def test_legacy_sequence_waits_for_authority_and_rebinds_manual_land(staged):
    """起飞已确认但尚未有空中快照时不提交；人工重发后只消费最后一张降落票。"""
    window, ros = staged
    service = window._upstream
    service.begin_mission = Mock(wraps=service.begin_mission)
    service.begin_landing = Mock(wraps=service.begin_landing)
    observations = []

    def confirm(title, message, *, critical, auto_execute):
        seq = window._upstream_sequence
        observations.append((seq.phase, seq.ticket, auto_execute))
        # 模态对话框会运行自己的事件循环，期间不能重入提交。
        window._refresh()
        return True

    window._confirm_action = confirm
    command = _command("03")
    window._handle_upstream_command(command)
    sequence = window._upstream_sequence
    assert window._inspection.current is command
    assert sequence.point_indexes == (23, 0, 0)
    assert sequence.photo_nos == ("pic-23", "", "")
    assert [point.calibration_tag_id for point in sequence.waypoints] == [7, 8, 1]
    plan = sequence.plan
    assert (plan.staged_command_id, plan.command_id) == (_command("02").command_id, command.command_id)
    assert (plan.client_no, plan.flight_type, plan.coordinate_frame) == ("UAV01001", 0, "odom")
    assert plan.route_tags is None
    with pytest.raises(FrozenInstanceError):
        plan.photo_nos = ()
    ros.results.append(CommandResult(1, 1, "takeoff", True, "起飞完成"))
    window._refresh()
    assert (sequence.phase, sequence.ticket) == ("waypoints_pending", None)
    assert [name for name, _ in ros.calls] == ["takeoff"]
    assert not window.waypoints.send_button.isEnabled()

    ros.current_snapshot = _operational_snapshot(armed=True)
    window._refresh()
    service.begin_mission.assert_called_once_with(
        2, "inspection", sequence.point_indexes, source_id=ros.source_id,
        command_id=command.command_id, waypoints=sequence.waypoints,
    )
    assert ros.calls[-1][1] == (
        sequence.waypoints, sequence.strategy, sequence.reference_generator,
        sequence.tracking_controller, sequence.photo_nos,
    )
    ros.results.append(CommandResult(2, 2, "waypoints", True, "航点完成"))
    window._refresh()
    assert window._land() == 4
    assert service.begin_landing.call_args_list == [call(3, command.command_id), call(4, command.command_id)]
    assert observations == [
        ("takeoff", None, True), ("waypoints_submitting", None, True),
        ("land_submitting", None, True), ("land", 3, False),
    ]
    assert [name for name, _ in ros.calls] == ["takeoff", "waypoints", "land", "land"]
    ros.results.append(CommandResult(3, 3, "land", True, "旧票完成"))
    window._refresh()
    assert (sequence.phase, sequence.ticket) == ("land", 4)
    assert window._inspection.current is command

    order = []
    observe, finish = service.observe_result, window._inspection.finish

    def record_result(result):
        order.append(("project", result.ticket, sequence.phase))
        observe(result)

    def record_finish():
        order.append(("finish", sequence.ticket, sequence.phase))
        finish()

    service.observe_result = record_result
    window._inspection.finish = record_finish
    ros.current_snapshot = _operational_snapshot(armed=False)
    ros.results.append(CommandResult(4, 4, "land", True, "落地"))
    window._refresh()
    assert order == [("project", 4, "land"), ("finish", 4, "land")]
    assert window._inspection.current is None
    assert (sequence.phase, sequence.ticket) == ("standby", None)
    assert sequence.plan is plan
    sequence.standby_not_before = 0
    window._refresh()
    assert window._upstream_sequence is None
    assert service.calls.count(("standby_release", None)) == 1


@pytest.mark.parametrize("preempt", [False, True], ids=["cancel", "emergency"])
def test_legacy_sequence_modal_exit_does_not_submit_a_replaced_inspection(staged, preempt):
    """航点确认被取消或紧急降落抢占后，旧调用返回不重复终结，也不提交旧航点。"""
    window, ros = staged

    def confirm(title, message, *, critical, auto_execute):
        if window._upstream_sequence.phase != "waypoints_submitting":
            return True
        if not preempt:
            return False
        window._confirm_action = lambda *args, **kwargs: True
        window._handle_upstream_command(_command("07"))
        return True

    window._confirm_action = confirm
    command = _command("03")
    window._handle_upstream_command(command)
    ros.current_snapshot = _operational_snapshot(armed=True)
    ros.results.append(CommandResult(1, 1, "takeoff", True, "起飞完成"))
    window._refresh()
    window._refresh()
    assert ros.current_snapshot.active_mode is FlightMode.HOVER
    assert [name for name, _ in ros.calls] == (["takeoff", "land"] if preempt else ["takeoff"])
    failures = [args for name, args in window._upstream.calls if name == "failure"]
    summary = "降落指令接管" if preempt else "巡检未完成"
    assert failures == [(command.command_id, summary, True)]
    if preempt:
        assert (window._upstream_sequence.kind, window._upstream_sequence.ticket) == ("emergency", 2)
    else:
        assert window._upstream_sequence is None
