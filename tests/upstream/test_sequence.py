"""单轮任务与命令状态仅使用值对象；无需启动窗口、ROS 或后台服务。"""

import subprocess
import sys
from dataclasses import FrozenInstanceError, replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from ground_station_core.models import CommandResult, FlightMode, MotionGuardMode, VehicleSnapshot
from ground_station_core.upstream import admission
from ground_station_core.upstream.inspection import Failure, interruption_reason
from ground_station_core.upstream.models import UpstreamAction, UpstreamCommand
from ground_station_core.upstream.route_adapter import AdaptedRoute
from ground_station_core.upstream.sequence import (
    Abort, Action, CommandState, Complete, ExecutionPlan, FlightSequence, HangarCheck, Landed, LandingRequest,
    LinkLanding, Progress, RouteInvalidated, RouteStaged, SequenceEnded, StationTask, Submission, TaskSignal,
    WaypointRequest, WaypointsStopped,
)
from ground_station_core.waypoint_io import Waypoint


def test_domain_imports_without_a_window_or_middleware():
    """在干净解释器中检查，避开其他测试已加载的 Qt/ROS 模块。"""
    subprocess.run([sys.executable, "-B", "-c", """
import sys
from ground_station_core.upstream.sequence import StationTask
StationTask()
assert not set(sys.modules).intersection({
    "PySide6", "rclpy", "ground_station_core.qt_ui", "ground_station_core.ros_controller",
    "ground_station_core.upstream.service", "ground_station_core.upstream.status_projector",
    "ground_station_core.ground_media_reader", "ground_station_core.upstream.simulation_media",
})
from ground_station_core.upstream import UpstreamCommunicationService
from ground_station_core.upstream.service import UpstreamCommunicationService as Service
assert UpstreamCommunicationService is Service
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
    assert seq.submitted(7) is None
    start = seq.progress
    with pytest.raises(FrozenInstanceError):
        seq.plan.command_id = "old"
    with pytest.raises(FrozenInstanceError):
        start.ticket = 3
    assert seq.result(CommandResult(1, 6, "takeoff", False, "过期")) is None
    assert seq.result(CommandResult(1, 7, "hover", True, "同号异命令")) is None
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
    assert seq.submitted(8) is None
    assert seq.result(CommandResult(4, 8, "waypoints", True, "完成")) is None
    assert seq.progress == Progress("inspection", "land_pending")
    assert seq.drive(snapshot, gates, countdown=False, now=3) is Action.LAND
    assert seq.drive(snapshot, gates, countdown=False, now=3) is None
    assert seq.submitted(9) is None
    seq.rebind_landing(10)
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
    assert seq.submitted(None) == Abort(reason)
    assert seq.progress == Progress("inspection", pending)
    assert seq.submitted(7) is None
    assert seq.result(CommandResult(1, 7, phase, False, "拒绝")) == Abort(f"{phase} 阶段失败：拒绝")


def test_return_waits_for_hover_and_only_checks_hangar_on_next_refresh():
    gates = SimpleNamespace(waypoint_send=True, hover=False, land=True)
    snapshot = VehicleSnapshot(armed=True)
    seq = FlightSequence("return", "waypoints_pending", ExecutionPlan())
    assert seq.drive(snapshot, gates, countdown=False, now=1) is None
    gates.hover = True
    assert seq.drive(snapshot, gates, countdown=False, now=1) is Action.WAYPOINTS
    seq.begin_waypoints()
    seq.submitted(3)
    seq.mark_abnormal()
    assert seq.progress == Progress("abnormal", "waypoints", 3)
    seq.result(CommandResult(1, 3, "waypoints", True, "完成"))
    alarm = VehicleSnapshot(vehicle_abnormal=True)
    assert seq.drive(alarm, gates, countdown=False, now=2) is None
    assert seq.progress == Progress("abnormal", "standby", standby_not_before=2)
    assert seq.drive(alarm, gates, countdown=False, now=2) is Action.CHECK_HANGAR
    check = HangarCheck(seq, alarm)
    assert check.resolve(in_hangar=False, mode="hardware") is None
    assert check.resolve(in_hangar=False, mode="simulation") is Action.CLEAR_ABNORMAL
    assert check.resolve(in_hangar=True, mode="hardware") is Action.CLEAR_ABNORMAL
    assert HangarCheck(seq, VehicleSnapshot()).resolve(in_hangar=True, mode="hardware") == Complete(
        "已降落且位于机库阈值内"
    )
    seq.clearing_abnormal(5)
    assert seq.result(CommandResult(2, 5, "clear_abnormal", True, "完成")) == Complete(
        "异常已清除，允许发送待机 01"
    )


@pytest.fixture
def staged_task():
    """不读适配文件，区分 02 的原始点和 03 插入的本地校准点。"""
    task = StationTask()
    points = (Waypoint(1, 2, 3, 0),)
    stage = UpstreamCommand(
        "client", "02", "接收", UpstreamAction.STAGE_WAYPOINTS, {}, points, (11,), ("A",),
        command_id="stage",
    )
    run = UpstreamCommand(
        "client", "03", "执行", UpstreamAction.EXECUTE_WAYPOINTS, {}, command_id="run",
    )
    route = AdaptedRoute("适配", points + (Waypoint(4, 5, 6, 0),), (11, 0), ("A", ""))
    assert list(task.route_staged(stage, route)) == [RouteStaged(stage, route), TaskSignal.BLOCK_STANDBY]
    return task, stage, run, route


def test_replacement_edit_and_rejection_have_distinct_feedback_ownership(staged_task):
    task, stage, run, route = staged_task
    original = task.inspection
    assert original.point_indexes == (11,)
    assert task.inspection.mapping(2) == ((11, 0), ("A", ""))
    assert list(task.editor_changed("编辑")) == [
        Failure(stage, "航线已被修改", "编辑", True), TaskSignal.RELEASE_STANDBY, RouteInvalidated("点号及照片映射已失效"),
    ]
    assert task.inspection.route is None and "映射已失效" in task.inspection.route_error
    assert original.route is route and original.command is stage
    task.editor_synced(3)
    assert task.inspection.mapping(3) == ((1, 2, 3), ())
    assert task.inspection.mapping(1) == ((1,), ())
    assert list(task.route_staged(stage, route)) == [RouteStaged(stage, route), TaskSignal.BLOCK_STANDBY]
    assert list(task.replace_route()) == [
        Failure(stage, "航线已被替换", "收到新的 02 航线", True), TaskSignal.RELEASE_STANDBY,
    ]
    assert task.inspection.route is None and "尚未成功适配" in task.inspection.route_error
    assert list(task.adaptation_failed("不可适配")) == [RouteInvalidated("不可适配")]
    assert task.inspection.route is None and task.inspection.route_error == "不可适配"
    assert list(task.route_staged(stage, route)) == [RouteStaged(stage, route), TaskSignal.BLOCK_STANDBY]
    assert list(task.reject(run, "预检失败")) == [
        Failure(run, "航点检查未通过", "预检失败", True), TaskSignal.RELEASE_STANDBY,
    ]
    assert list(task.reject(run, "重试")) == []
    assert task.inspection.route is route and task.inspection.route_error == "本轮巡检已结束"


def test_inspection_plan_uses_staged_identity_and_execution_mapping(staged_task):
    task, stage, run, route = staged_task
    with pytest.raises(FrozenInstanceError):
        task.inspection.route_error = "不可覆盖"
    plan = ExecutionPlan.for_inspection(
        task.inspection, run, waypoints=route.waypoints, coordinate_frame="map",
        strategy=ExecutionPlan.strategy, reference_generator=ExecutionPlan.reference_generator,
        tracking_controller=ExecutionPlan.tracking_controller, tag_search=True, motion_guard=MotionGuardMode.ENFORCE,
    )
    assert plan == ExecutionPlan(
        waypoints=route.waypoints, point_indexes=(11, 0), photo_nos=("A", ""),
        command_id=run.command_id, origin=run.origin, staged_command_id=stage.command_id,
        coordinate_frame="map", tag_search=True, motion_guard=MotionGuardMode.ENFORCE,
    )
    assert task.inspection.command is stage and task.inspection.point_indexes == (11,)


def test_ownership_is_consumed_before_feedback_and_ticket_released_afterwards(staged_task):
    task, stage, run, route = staged_task
    task.editor_synced(route)
    assert task.inspection.point_indexes == route.point_indexes and task.inspection.photo_nos == route.photo_nos
    seq = task.begin_inspection(run, ExecutionPlan(command_id="run"))
    seq.begin_waypoints()
    task.queued("waypoints")
    task.bind_waypoints(7)
    seq.submitted(7)
    assert list(task.reject(stage, "忙")) == [Failure(stage, "航线未被接受", "忙", False)]
    assert list(task.reject(run, "重复")) == []
    effects = task.interrupt("地面站手动接管", "人工悬停")
    assert next(effects) == Failure(run, "地面站手动接管", "人工悬停", True)
    assert task.inspection.command is None and task.inspection.route_error == "本轮巡检已结束"
    assert task.sequence is seq and task.commands.waypoint_ticket == 7
    assert list(task.interrupt("机载连接中断", "掉线")) == []
    assert next(effects) == WaypointsStopped("地面站手动接管")
    assert task.commands == CommandState() and task.sequence is seq
    assert next(effects) is TaskSignal.RELEASE_STANDBY
    assert task.sequence is None
    assert list(effects) == [SequenceEnded("inspection", 7, "人工悬停", True)]
    assert list(task.session_ended("地面站已断开", "清理")) == []


def test_interruption_priority_for_staged_and_airborne_tasks():
    alarm = VehicleSnapshot(active_mode=FlightMode.FAILSAFE, status_message="保护中", lease_owner="other")
    assert interruption_reason(alarm, None) == ("机载连接中断", "机载在线=False，飞控连接=False")
    connected = replace(alarm, onboard_available=True, connected=True)
    assert interruption_reason(connected, None) is None
    assert interruption_reason(connected, "standby") is None
    assert interruption_reason(connected, "land_pending") == ("失联保护", "保护中")
    external = replace(connected, active_mode=FlightMode.IDLE, failsafe_reason="模式被外部切换")
    assert interruption_reason(external, "land_pending") == ("外部接管", "模式被外部切换")
    manual = replace(connected, active_mode=FlightMode.KEYBOARD, status_message="")
    assert interruption_reason(manual, "land_pending") == ("地面站手动接管", "切换到键盘模式")
    idle = replace(connected, active_mode=FlightMode.IDLE)
    assert interruption_reason(idle, "land_pending") == ("控制权丢失", "租约持有者=other")
    restored = replace(idle, control_authority=True)
    assert interruption_reason(restored, "land_pending") == ("飞行意外结束", "未收到巡检降落终态，飞机已解除武装")


def test_command_admission_preserves_confirmation_and_session_priority(staged_task):
    _, stage, run, _ = staged_task
    before = dict(active=True, mode="hardware", manual_confirmation=True, countdown=True)
    assert admission.before_refresh(replace(stage, flight_type=1), **before) == admission.Rejection(
        "命令投递期间飞行会话已变化", feedback_only=True,
    )
    for command in (stage, run):
        assert admission.before_refresh(command, **before) == admission.Rejection(
            "正在人工确认航点，已保留本轮航线，请在任务结束或取消后重发",
        )
    before["manual_confirmation"] = False
    assert admission.before_refresh(run, **before) == admission.Rejection("上位机操作正在倒计时")
    assert {action for action in UpstreamAction
            if admission.before_refresh(replace(run, action=action), **before) is None} == {
        UpstreamAction.LAND, UpstreamAction.EMERGENCY_LAND,
    }
    gates = SimpleNamespace(takeoff=False, land=True, waypoint_edit=False, flight_reason="等待")
    after = dict(active=True, mode="hardware", shutting_down=False, busy=True, inspecting=True)
    assert admission.after_refresh(run.action, gates, **after) == "地面站工作流正忙或正在退出"
    assert admission.after_refresh(UpstreamAction.LAND, gates, **after) is None
    after["busy"] = False
    assert admission.after_refresh(stage.action, gates, **after) == "03 巡检未结束，已保留本轮航线及照片映射，请结束后重发 02"
    after["inspecting"] = False
    assert admission.after_refresh(stage.action, gates, **after) == "当前任务状态不允许替换航点列表"
    assert admission.after_refresh(UpstreamAction.TAKEOFF, gates, **after) == "等待"
    after["shutting_down"] = True
    assert admission.after_refresh(UpstreamAction.EMERGENCY_LAND, gates, **after) == "地面站工作流正忙或正在退出"


def test_inspection_and_return_gates_keep_first_blocking_reason():
    snapshot = VehicleSnapshot(vehicle_abnormal=True, vehicle_abnormal_reason="保护", armed=True)
    gates = SimpleNamespace(takeoff=False, flight_reason="等待")
    check = admission.inspection_gate_error
    assert check(snapshot, gates, has_points=False, sequence_active=True) == "GUI 航点列表为空，请先下发命令 02"
    assert check(snapshot, gates, has_points=True, sequence_active=True) == "已有上位机组合动作正在执行"
    assert check(snapshot, gates, has_points=True, sequence_active=False) == "保护"
    normal = replace(snapshot, vehicle_abnormal=False)
    assert check(normal, gates, has_points=True, sequence_active=False) == "飞行器已在飞行，命令 03 必须从起飞开始"
    grounded = replace(normal, armed=False)
    assert check(grounded, gates, has_points=True, sequence_active=False) == "等待"
    gates.takeoff = True
    assert check(grounded, gates, has_points=True, sequence_active=False) is None
    assert admission.return_conflict(grounded, "emergency") == "返航或降落组合已在执行"
    assert admission.return_conflict(grounded, "inspection") == "飞行器尚未起飞"
    assert admission.return_conflict(normal, "inspection") is None


def test_countdown_stops_on_connection_authority_or_session_change():
    countdown = admission.Countdown("hardware", deadline=13.0)
    session = dict(mode="hardware", shutting_down=False, environment_active=True)
    snapshot = VehicleSnapshot(onboard_available=True, connected=True, control_authority=True)
    assert countdown.active(snapshot, **session)
    for field in ("onboard_available", "connected", "control_authority"):
        assert not countdown.active(replace(snapshot, **{field: False}), **session)
    for change in (dict(mode="simulation"), dict(shutting_down=True), dict(environment_active=False)):
        assert not countdown.active(snapshot, **(session | change))
    assert [countdown.remaining(t) for t in (10, 11, 12.99, 13, 14)] == [3, 2, 1, 0, 0]


def test_nested_approval_cannot_commit_an_old_round_with_the_same_plan(staged_task):
    task, _, run, _ = staged_task
    plan = ExecutionPlan(command_id="run")
    original = task.begin_inspection(run, plan)
    assert list(task.abort("取消"))[-1] == SequenceEnded("inspection", None, "取消", True)
    current = task.begin_inspection(run, plan)
    assert task.prepare_waypoints(original) is None
    assert task.submitted(original, None) is Submission.SUPERSEDED
    assert task.submitted(original, 2) is Submission.SUPERSEDED
    assert original.ticket is None and current.ticket is None
    assert task.submitted(current, 3) is Submission.QUEUED
    assert current.ticket == 3
    assert list(task.sequence_result(CommandResult(1, 2, "takeoff", False, "迟到"))) == []
    assert task.sequence is current and task.inspection.command is run


def test_reliable_landing_hands_failure_ownership_to_media_before_standby(staged_task):
    task, _, run, _ = staged_task
    seq = task.begin_inspection(run, ExecutionPlan(command_id="run"))
    assert task.submitted(seq, 1) is Submission.QUEUED
    assert list(task.sequence_result(CommandResult(1, 1, "takeoff", True, "完成"))) == []
    gates = SimpleNamespace(waypoint_send=True, land=True)
    airborne = VehicleSnapshot(armed=True)
    request = task.advance(airborne, gates, countdown=False, now=1)
    assert request == WaypointRequest(seq, False) and request.mission_kind == "inspection"
    assert seq.progress == Progress("inspection", "waypoints_submitting")
    assert task.advance(airborne, gates, countdown=False, now=1) is None
    assert task.submitted(seq, 2) is Submission.QUEUED
    assert list(task.sequence_result(CommandResult(2, 2, "waypoints", True, "完成"))) == []
    landing = task.advance(airborne, gates, countdown=False, now=1)
    assert landing == LandingRequest(seq)
    assert landing.link(3) == LinkLanding(3, "run", inspection=True)
    assert task.advance(airborne, gates, countdown=False, now=1) is None
    assert task.submitted(seq, 3) is Submission.QUEUED
    assert list(task.land_queued(4, manual=True, rebind=True)) == [LinkLanding(4, "run", rebind=True)]
    assert list(task.sequence_result(CommandResult(3, 3, "land", True, "旧票"))) == []
    assert task.inspection.command is run
    assert list(task.sequence_result(CommandResult(4, 4, "land", True, "完成"))) == [Landed(seq)]
    assert seq.progress == Progress("inspection", "standby")
    assert task.inspection.command is None
    assert list(task.observe(VehicleSnapshot())) == []
    task.standby_delay_read(Landed(seq), now=5.25, delay=2.5)
    assert seq.standby_not_before == 7.75
    assert task.advance(VehicleSnapshot(), gates, countdown=False, now=7.74) is None
    assert task.advance(VehicleSnapshot(), gates, countdown=False, now=7.75) == Complete("巡检已降落且待机延时结束")
    assert list(task.complete("待机")) == [
        TaskSignal.RELEASE_STANDBY, SequenceEnded("inspection", None, "待机", False),
    ]


def test_return_and_alarm_preserve_the_in_flight_ticket_during_hangar_checks():
    task = StationTask()
    alarm = VehicleSnapshot(vehicle_abnormal=True)
    gates = SimpleNamespace(hover=True, land=True)
    assert task.advance(alarm, gates, countdown=False, now=1) is None
    sequence = task.begin_return("return", ExecutionPlan())
    request = task.prepare_waypoints(sequence)
    assert request == WaypointRequest(sequence, True) and request.mission_kind == "return"
    assert task.submitted(sequence, 1) is Submission.QUEUED
    assert task.abnormal_handled()
    assert list(task.sequence_result(CommandResult(1, 1, "waypoints", True, "完成"))) == []
    assert task.advance(alarm, gates, countdown=False, now=1) is None
    check = task.advance(alarm, gates, countdown=False, now=1)
    assert check == HangarCheck(sequence, alarm)
    assert check.resolve(in_hangar=False, mode="simulation") is Action.CLEAR_ABNORMAL
    task.abnormal_clear_queued(sequence, 4)
    assert task.commands.pending == {"clear_abnormal"}
    assert sequence.progress == Progress("abnormal", "clear_abnormal", 4, standby_not_before=1)


def test_emergency_landing_blocks_before_owning_the_ticket_and_preserves_alarm(staged_task):
    task, stage, run, _ = staged_task
    emergency = replace(run, action=UpstreamAction.EMERGENCY_LAND, command_no="07")
    effects = task.landing_requested(emergency, 9)
    assert next(effects) == Failure(stage, "降落指令接管", "上位机命令 07", True)
    assert next(effects) is TaskSignal.RELEASE_STANDBY
    assert next(effects) == LinkLanding(9, run.command_id, origin=run.origin)
    assert next(effects) is TaskSignal.BLOCK_STANDBY
    assert task.sequence is None
    assert list(effects) == []
    assert task.sequence.progress == Progress("emergency", "land", 9)
    assert task.abnormal_handled()
    assert task.sequence.progress == Progress("abnormal", "land", 9)
    assert list(task.session_ended("断开", "清理")) == []
    assert not task.abnormal_handled() and task.sequence is None
