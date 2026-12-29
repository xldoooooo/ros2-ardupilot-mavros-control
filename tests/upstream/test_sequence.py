"""单轮任务与命令状态仅使用值对象；无需启动窗口、ROS 或后台服务。"""

import subprocess
import sys
from dataclasses import FrozenInstanceError, replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from ground_station_core.models import CommandResult, VehicleSnapshot
from ground_station_core.upstream.sequence import (
    Abort, Action, CommandState, Complete, ExecutionPlan, FlightSequence, Progress, StationTask,
)


def test_domain_imports_without_a_window_or_middleware():
    """在干净解释器中检查，避开其他测试已加载的 Qt/ROS 模块。"""
    subprocess.run([sys.executable, "-B", "-c", """
import sys
from ground_station_core.upstream.sequence import StationTask
StationTask()
assert not set(sys.modules).intersection({
    "PySide6", "rclpy", "ground_station_core.qt_ui", "ground_station_core.ros_controller",
})
"""], cwd=Path(__file__).resolve().parents[2], check=True)


def test_waypoint_ticket_changes_only_after_queue_and_terminal_projection():
    task = StationTask()
    task.queued("waypoints")
    task.bind_waypoints(1)
    task.queued("waypoints")
    before_binding = task.commands
    task.bind_waypoints(2)
    assert before_binding == CommandState(frozenset({"waypoints"}), True, 1)
    with pytest.raises(FrozenInstanceError):
        before_binding.waypoint_ticket = 7
    assert not task.receive(CommandResult(1, 1, "waypoints", False, "旧任务"))
    assert not task.interrupt_waypoints(1)
    assert task.receive(CommandResult(3, 2, "waypoints", True, "推进", final=False))
    assert task.commands == CommandState(frozenset({"waypoints"}), True, 2, 3)
    assert task.receive(CommandResult(2, 2, "waypoints", True, "完成"))
    assert task.commands == CommandState(frozenset(), True, 2, 3)
    assert task.finish_waypoints(2)
    assert task.commands == CommandState(last_result_sequence=3)


def test_interrupt_releases_matching_waypoints_and_session_reset_retains_cursor():
    task = StationTask()
    task.queued("navigation_mode")
    task.queued("waypoints")
    task.bind_waypoints(5)
    assert task.interrupt_waypoints(5)
    assert not task.receive(CommandResult(7, 5, "waypoints", False, "迟到"))
    assert task.commands == CommandState(frozenset({"navigation_mode"}), last_result_sequence=7)
    task.queued("waypoints")
    task.bind_waypoints(6)
    task.reset_commands()
    assert task.commands == CommandState(last_result_sequence=7)


def test_frozen_plan_survives_nested_approval_and_terminal_result_events():
    """副本、票号和提交中的锁分别核对，旧结果与非终态不改变进度。"""
    gates = SimpleNamespace(waypoint_send=True, hover=False, land=True)
    plan = ExecutionPlan(command_id="run", staged_command_id="", coordinate_frame="odom")
    seq = FlightSequence("inspection", "takeoff", plan)
    assert seq.submitted("takeoff", 7) is None
    start = seq.progress
    with pytest.raises(FrozenInstanceError):
        seq.plan.command_id = "old"
    with pytest.raises(FrozenInstanceError):
        start.ticket = 3
    assert seq.result(CommandResult(1, 6, "takeoff", False, "过期")) is None
    assert seq.result(CommandResult(2, 7, "takeoff", True, "进度", final=False)) is None
    assert seq.progress == start
    assert seq.result(CommandResult(3, 7, "takeoff", True, "完成")) is None
    assert seq.progress == Progress("inspection", "waypoints_pending")
    snapshot = VehicleSnapshot(armed=True)
    assert seq.drive(snapshot, gates, countdown=True, now=1) is None
    assert seq.drive(replace(snapshot, armed=False), gates, countdown=False, now=1) is None
    assert seq.drive(snapshot, gates, countdown=False, now=1) is Action.WAYPOINTS
    seq.begin_waypoints()
    assert seq.drive(snapshot, gates, countdown=False, now=2) is None
    assert seq.submitted("waypoints", 8) is None
    assert seq.result(CommandResult(4, 8, "waypoints", True, "完成")) is None
    assert seq.progress == Progress("inspection", "land_pending")
    assert seq.drive(snapshot, gates, countdown=False, now=3) is Action.LAND
    assert seq.drive(snapshot, gates, countdown=False, now=3) is None
    assert seq.submitted("land", 9) is None
    assert seq.submitted("land", 10) is None
    assert seq.result(CommandResult(5, 9, "land", False, "已重发")) is None
    assert seq.result(CommandResult(6, 10, "land", True, "完成")) is Action.LANDED
    assert seq.progress == Progress("inspection", "land", 10)
    seq.landed()
    seq.wait_until(15)
    assert seq.drive(snapshot, gates, countdown=False, now=15) is None
    grounded = replace(snapshot, armed=False)
    assert seq.drive(grounded, gates, countdown=False, now=14.9) is None
    assert seq.drive(grounded, gates, countdown=False, now=15) == Complete("巡检已降落且待机延时结束")
    assert seq.plan is plan
    assert start == Progress("inspection", "takeoff", 7)


@pytest.mark.parametrize(("phase", "pending", "reason"), [
    ("takeoff", "takeoff", "起飞操作已取消或未进入发送队列"),
    ("waypoints", "waypoints_submitting", "航点阶段未进入本地发送队列"),
    ("land", "land_submitting", "降落操作已取消或未进入发送队列"),
])
def test_queue_cancellation_and_reliable_failure_keep_reason(phase, pending, reason):
    seq = FlightSequence("inspection", pending, ExecutionPlan())
    assert seq.submitted(phase, None) == Abort(reason)
    assert seq.progress == Progress("inspection", pending)
    assert seq.submitted(phase, 7) is None
    assert seq.result(CommandResult(1, 7, phase, False, "拒绝")) == Abort(f"{phase} 阶段失败：拒绝")


def test_return_waits_for_hover_and_only_checks_hangar_on_next_refresh():
    gates = SimpleNamespace(waypoint_send=True, hover=False, land=True)
    snapshot = VehicleSnapshot(armed=True)
    seq = FlightSequence("return", "waypoints_pending", ExecutionPlan())
    assert seq.drive(snapshot, gates, countdown=False, now=1) is None
    gates.hover = True
    assert seq.drive(snapshot, gates, countdown=False, now=1) is Action.WAYPOINTS
    seq.begin_waypoints()
    seq.submitted("waypoints", 3)
    seq.mark_abnormal()
    assert seq.progress == Progress("abnormal", "waypoints", 3)
    seq.result(CommandResult(1, 3, "waypoints", True, "完成"))
    alarm = VehicleSnapshot(vehicle_abnormal=True)
    assert seq.drive(alarm, gates, countdown=False, now=2) is None
    assert seq.progress == Progress("abnormal", "standby", standby_not_before=2)
    assert seq.drive(alarm, gates, countdown=False, now=2) is Action.CHECK_HANGAR
    assert seq.hangar_checked(alarm, in_hangar=False, mode="hardware") is None
    assert seq.hangar_checked(alarm, in_hangar=False, mode="simulation") is Action.CLEAR_ABNORMAL
    assert seq.hangar_checked(alarm, in_hangar=True, mode="hardware") is Action.CLEAR_ABNORMAL
    assert seq.hangar_checked(VehicleSnapshot(), in_hangar=True, mode="hardware") == Complete(
        "已降落且位于机库阈值内"
    )
    seq.submitted("clear_abnormal", 5)
    assert seq.result(CommandResult(2, 5, "clear_abnormal", True, "完成")) == Complete(
        "异常已清除，允许发送待机 01"
    )
