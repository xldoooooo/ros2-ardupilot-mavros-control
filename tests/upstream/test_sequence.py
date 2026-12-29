"""不启动 Qt 或 ROS，逐步核对组合动作与进度。"""

from dataclasses import replace
from types import SimpleNamespace

import pytest

from ground_station_core.models import CommandResult, FlightMode, VehicleSnapshot
from ground_station_core.upstream.inspection import interruption_reason
from ground_station_core.upstream.models import UpstreamAction
from ground_station_core.upstream.sequence import (
    Abort,
    Advance,
    Complete,
    Countdown,
    DriveAction,
    FlightSequence,
    can_preempt_countdown,
    drive_action,
    hangar_action,
    result_transition,
    standby_action,
    submission_transition,
)


@pytest.mark.parametrize(("kind", "phase", "expected"), [
    ("inspection", "takeoff", Advance("waypoints_pending")),
    ("return", "waypoints", Advance("land_pending")),
    ("inspection", "land", Advance("standby", finish_inspection=True)),
    ("return", "land", Advance("standby")),
    ("abnormal", "clear_abnormal", Complete("异常已清除，允许发送待机 01")),
])
def test_result_transition_requires_current_final_ticket(kind, phase, expected):
    """只计算下一步，留给调用方按原顺序消费终态、移交和清票。"""
    seq = FlightSequence(kind, phase, ticket=8)
    assert result_transition(seq, None) is None
    assert result_transition(seq, CommandResult(1, 7, phase, False, "迟到")) is None
    assert result_transition(seq, CommandResult(2, 8, phase, True, "进度", final=False)) is None
    assert result_transition(seq, CommandResult(3, 8, phase, False, "拒绝")) == Abort(f"{phase} 阶段失败：拒绝")
    assert result_transition(seq, CommandResult(4, 8, phase, True, "完成")) == expected
    assert (seq.phase, seq.ticket) == (phase, 8)


@pytest.mark.parametrize(("phase", "pending", "reason"), [
    ("takeoff", "takeoff", "起飞操作已取消或未进入发送队列"),
    ("waypoints", "waypoints_submitting", "航点阶段未进入本地发送队列"),
    ("land", "land_submitting", "降落操作已取消或未进入发送队列"),
])
def test_submission_must_still_own_the_current_round(phase, pending, reason):
    seq = FlightSequence("inspection", pending)
    other = FlightSequence("inspection", pending)
    assert submission_transition(other, seq, phase, 9) is None
    assert submission_transition(None, seq, phase, None) is None
    assert submission_transition(seq, seq, phase, None) == Abort(reason)
    assert submission_transition(seq, seq, phase, 9) == Advance(phase, ticket=9)
    assert (seq.phase, seq.ticket) == (pending, None)


@pytest.mark.parametrize(("kind", "phase", "armed", "gate", "expected"), [
    ("inspection", "waypoints_pending", True, "waypoint_send", DriveAction.SUBMIT_WAYPOINTS),
    ("return", "waypoints_pending", True, "hover", DriveAction.SUBMIT_WAYPOINTS),
    ("inspection", "waypoints_pending", False, "waypoint_send", None),
    ("inspection", "waypoints_submitting", True, "waypoint_send", None),
    ("inspection", "land_pending", True, "land", DriveAction.SUBMIT_LAND),
    ("inspection", "land_submitting", True, "land", None),
    ("return", "land_pending", False, None, DriveAction.ENTER_STANDBY),
    ("inspection", "standby", True, None, None),
    ("inspection", "standby", False, None, DriveAction.CHECK_STANDBY),
])
def test_drive_selects_only_the_relevant_gate(kind, phase, armed, gate, expected):
    seq = FlightSequence(kind, phase)
    snapshot = VehicleSnapshot(armed=armed)
    gates = SimpleNamespace(waypoint_send=False, hover=False, land=False)
    if gate:
        assert drive_action(seq, snapshot, gates, countdown=False) is None
        setattr(gates, gate, True)
    assert drive_action(seq, snapshot, gates, countdown=True) is None
    assert drive_action(seq, snapshot, gates, countdown=False) == expected
    assert seq.phase == phase


def test_standby_checks_hangar_only_after_deadline_and_outside_inspection():
    seq = FlightSequence("inspection", "standby", standby_not_before=10.0)
    assert standby_action(seq, 9.9) is None
    assert standby_action(seq, 10.0) == Complete("巡检已降落且待机延时结束")
    seq = FlightSequence("abnormal", "standby", standby_not_before=10.0)
    assert standby_action(seq, 10.0) is DriveAction.CHECK_HANGAR
    alarm = VehicleSnapshot(vehicle_abnormal=True)
    assert hangar_action(seq, alarm, in_hangar=False, mode="hardware") is None
    assert hangar_action(seq, alarm, in_hangar=False, mode="simulation") is DriveAction.CLEAR_ABNORMAL
    assert hangar_action(seq, alarm, in_hangar=True, mode="hardware") is DriveAction.CLEAR_ABNORMAL
    assert hangar_action(seq, VehicleSnapshot(), in_hangar=True, mode="hardware") == Complete("已降落且位于机库阈值内")


def test_countdown_cancel_preemption_and_deadline():
    countdown = Countdown("hardware", deadline=13.0)
    session = dict(mode="hardware", shutting_down=False, environment_active=True)
    snapshot = VehicleSnapshot(onboard_available=True, connected=True, control_authority=True)
    assert countdown.active(snapshot, **session)
    for field in ("onboard_available", "connected", "control_authority"):
        assert not countdown.active(replace(snapshot, **{field: False}), **session)
    for change in (dict(mode="simulation"), dict(shutting_down=True), dict(environment_active=False)):
        assert not countdown.active(snapshot, **(session | change))
    assert [countdown.remaining(t) for t in (10, 11, 12.99, 13, 14)] == [3, 2, 1, 0, 0]
    assert {action for action in UpstreamAction if can_preempt_countdown(action)} == {
        UpstreamAction.LAND, UpstreamAction.EMERGENCY_LAND,
    }


def test_interruption_reports_one_reason_in_original_priority_order():
    """02 仅受断连影响，03 可靠落地前优先报告模式接管，再报告控制权或意外解除武装。"""
    seq = FlightSequence("inspection", "land_pending")
    alarm = VehicleSnapshot(
        active_mode=FlightMode.FAILSAFE, status_message="保护中", lease_owner="other",
    )
    assert interruption_reason(None, alarm) == ("机载连接中断", "机载在线=False，飞控连接=False")
    connected = replace(alarm, onboard_available=True, connected=True)
    assert interruption_reason(None, connected) is None
    assert interruption_reason(seq, connected) == ("失联保护", "保护中")
    external = replace(connected, active_mode=FlightMode.IDLE, failsafe_reason="模式被外部切换")
    assert interruption_reason(seq, external) == ("外部接管", "模式被外部切换")
    manual = replace(connected, active_mode=FlightMode.KEYBOARD, status_message="")
    assert interruption_reason(seq, manual) == ("地面站手动接管", "切换到键盘模式")
    idle = replace(connected, active_mode=FlightMode.IDLE)
    assert interruption_reason(seq, idle) == ("控制权丢失", "租约持有者=other")
    restored = replace(idle, control_authority=True)
    assert interruption_reason(seq, restored) == ("飞行意外结束", "未收到巡检降落终态，飞机已解除武装")
    assert interruption_reason(FlightSequence("inspection", "standby"), connected) is None
