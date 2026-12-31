"""ground_station 单会话任务状态。窗口提交事件并读取不可变快照，领域层不持有 UI 或通讯对象。"""

from __future__ import annotations

from collections.abc import Iterator
from dataclasses import dataclass, replace
from enum import Enum, auto
from typing import TYPE_CHECKING

from ..models import (
    CommandResult,
    VehicleSnapshot,
    WaypointFlightStrategy,
    WaypointReferenceGenerator,
    WaypointTrackingController,
)
from ..waypoint_confirmation import WaypointSession
from ..waypoint_io import RouteTag, Waypoint
from .admission import FlightGates
from .inspection import Failure, Inspection, InspectionState, failure_summary, interruption_reason
from .models import CommandOrigin, RejectedRoute, UpstreamAction, UpstreamCommand
from .route_adapter import AdaptedRoute

if TYPE_CHECKING:
    from .simulation_media import SampleFiles


@dataclass(frozen=True)
class CommandState:
    """本地待办按名称互锁，航点另用票据区别当前任务和被覆盖的旧任务。"""

    pending: frozenset[str] = frozenset()
    waypoint_running: bool = False
    waypoint_ticket: int | None = None
    last_result_sequence: int = 0


# 返航保留原来的 FCU local 四元组，经过原提交入口时才规范为 Waypoint。
FlightPoints = tuple[Waypoint | tuple[float, float, float, float], ...]


@dataclass(frozen=True, kw_only=True)
class ExecutionPlan:
    """确认时的内容与来源。该快照不替代提交时对当前坐标、策略和标记表的复核。"""

    # 组合进入时的飞行授权。上位机反馈仍按命令原始来源路由。
    session: WaypointSession | None = None
    waypoints: FlightPoints = ()
    point_indexes: tuple[int, ...] = ()
    photo_nos: tuple[str, ...] = ()
    strategy: WaypointFlightStrategy = WaypointFlightStrategy.STRAIGHT
    reference_generator: WaypointReferenceGenerator = WaypointReferenceGenerator.STEP_POSITION
    tracking_controller: WaypointTrackingController = WaypointTrackingController.POSITION_PD_DOB
    tag_search: bool = False
    # 适配航线只使用机载缓存。本地航线保留原始 Tag 表副本，避免引用可变编辑器。
    route_tags: tuple[tuple[int, RouteTag], ...] = ()
    coordinate_frame: str = ""
    navigation_map: str = ""
    command_id: str = ""
    client_no: str = ""
    flight_type: int | None = None
    station_url: str = ""
    # 本地执行没有 02；协议允许无业务编号的 02，须区分 None 与空串。
    staged_command_id: str | None = None
    profile_version: str = ""
    sample_files: SampleFiles | None = None

    @property
    def origin(self) -> CommandOrigin | None:
        """上位机触发的组合保留收件来源，本地自动返航沿用当前连接。"""
        if self.flight_type is None:
            return None
        return CommandOrigin(self.station_url, self.client_no, self.flight_type)

    @classmethod
    def for_inspection(
        cls, state: InspectionState, command: UpstreamCommand, *, waypoints: tuple[Waypoint, ...],
        coordinate_frame: str, strategy: WaypointFlightStrategy, reference_generator: WaypointReferenceGenerator,
        tracking_controller: WaypointTrackingController, tag_search: bool, navigation_map: str = "",
        session: WaypointSession | None = None,
    ) -> ExecutionPlan:
        """03 的点号和照片来自本轮映射，执行身份来自 03，另保留 02 业务号供确认。"""
        staged = state.command
        indexes, photos = state.mapping(len(waypoints))
        return cls(
            session=session, coordinate_frame=coordinate_frame, client_no=command.client_no, flight_type=command.flight_type,
            station_url=command.station_url, navigation_map=navigation_map,
            staged_command_id=staged.command_id if staged and staged.command_no == "02" else None,
            profile_version=state.route.profile_version if state.route is not None else "",
            command_id=command.command_id, waypoints=waypoints, point_indexes=indexes, photo_nos=photos,
            strategy=strategy, reference_generator=reference_generator, tracking_controller=tracking_controller,
            tag_search=tag_search,
        )


@dataclass(frozen=True)
class Progress:
    """单个阶段的可靠票据与待机截止时间。"""

    kind: str
    phase: str
    ticket: int | None = None
    standby_not_before: float = 0.0


@dataclass(frozen=True)
class Abort:
    reason: str


@dataclass(frozen=True)
class Complete:
    reason: str


class Submission(Enum):
    """空票表示本轮取消，已被抢占的轮次则忽略任何排队结果。"""

    SUPERSEDED = auto()
    QUEUED = auto()


class Action(Enum):
    """由界面在原调用位置执行 I/O，领域对象只选择下一步。"""

    WAYPOINTS = auto()
    LAND = auto()
    LANDED = auto()
    CHECK_HANGAR = auto()
    CLEAR_ABNORMAL = auto()


class FlightSequence:
    """单轮组合动作。进度以值替换，轮次身份在嵌套事件循环中保持不变。"""

    def __init__(self, kind: str, phase: str, plan: ExecutionPlan, *, ticket: int | None = None):
        self._plan = plan
        self._progress = Progress(kind, phase, ticket)

    @property
    def plan(self) -> ExecutionPlan:
        return self._plan

    @property
    def progress(self) -> Progress:
        return self._progress

    @property
    def kind(self) -> str:
        return self._progress.kind

    @property
    def phase(self) -> str:
        return self._progress.phase

    @property
    def ticket(self) -> int | None:
        return self._progress.ticket

    @property
    def standby_not_before(self) -> float:
        return self._progress.standby_not_before

    def submission_session(self, current: WaypointSession) -> WaypointSession | None:
        """每个自动阶段只准使用原飞行授权，已启动的巡检允许切换上位机显示站。"""
        session = self.plan.session
        if session is None or not session.authorized:
            return None
        if self.phase != "takeoff":
            # 倒计时仍核对当时的站点。执行期间换站不改变已提交任务的反馈来源。
            session = replace(session, station=current.station)
        return session if session == current else None

    def mark_abnormal(self) -> None:
        """返航和紧急降落保留正在执行的票据，只改变入库后的处理。"""
        self._progress = replace(self._progress, kind="abnormal")

    def begin_waypoints(self) -> None:
        """先退出 pending，再允许打开确认框或嵌套刷新。"""
        self._progress = replace(self._progress, phase="waypoints_submitting")

    def submitted(self, ticket: int | None) -> Abort | None:
        """确认成功才从 submitting 进入执行阶段，取消时保留原阶段供失败诊断。"""
        phase = self.phase.removesuffix("_submitting")
        if ticket is None:
            return Abort({
                "takeoff": "起飞操作已取消或未进入发送队列",
                "waypoints": "航点阶段未进入本地发送队列",
                "land": "降落操作已取消或未进入发送队列",
            }[phase])
        self._progress = replace(self._progress, phase=phase, ticket=ticket)
        return None

    def rebind_landing(self, ticket: int) -> None:
        """人工重发 LAND 后只认新票。"""
        self._progress = replace(self._progress, ticket=ticket)

    def clearing_abnormal(self, ticket: int) -> None:
        self._progress = replace(self._progress, phase="clear_abnormal", ticket=ticket)

    def result(self, result: object) -> Action | Abort | Complete | None:
        """只认本轮票据的可靠终态。LAND 须先把巡检反馈移交给媒体，再清票。"""
        if (not isinstance(result, CommandResult) or not result.final
                or result.ticket != self.ticket or result.command != self.phase):
            return None
        if not result.success:
            return Abort(f"{self.phase} 阶段失败：{result.message}")
        if self.phase == "takeoff":
            self._progress = Progress(self.kind, "waypoints_pending")
        elif self.phase == "waypoints":
            self._progress = Progress(self.kind, "land_pending")
        elif self.phase == "land":
            return Action.LANDED
        elif self.phase == "clear_abnormal":
            return Complete("异常已清除，允许发送待机 01")
        return None

    def landed(self) -> None:
        """可靠落地移交后先清票，再取待机策略与单调时钟。"""
        self._progress = Progress(self.kind, "standby")

    def wait_until(self, deadline: float) -> None:
        self._progress = replace(self._progress, standby_not_before=deadline)

    def drive(
        self, snapshot: VehicleSnapshot, gates: FlightGates, *, countdown: bool, now: float,
    ) -> Action | Complete | None:
        """每轮至多请求一个动作。倒计时允许降落抢占，期间不推进旧阶段。"""
        if countdown:
            return None
        if self.phase == "waypoints_pending" and snapshot.armed:
            allowed = gates.waypoint_send if self.kind == "inspection" else gates.hover
            return Action.WAYPOINTS if allowed else None
        if self.phase == "land_pending":
            if not snapshot.armed:
                self._progress = Progress(self.kind, "standby", standby_not_before=now)
                return None
            if gates.land:
                self._progress = Progress(self.kind, "land_submitting")
                return Action.LAND
        if self.phase == "standby" and not snapshot.armed and now >= self.standby_not_before:
            if self.kind == "inspection":
                return Complete("巡检已降落且待机延时结束")
            return Action.CHECK_HANGAR
        return None


@dataclass(frozen=True)
class WaypointRequest:
    """航点提交前锁定本轮身份。返航允许覆盖在途任务，并使用 FCU local 坐标。"""

    sequence: FlightSequence
    returning: bool

    @property
    def mission_kind(self) -> str:
        return "return" if self.returning else "inspection"


@dataclass(frozen=True)
class LandingRequest:
    sequence: FlightSequence

    def link(self, ticket: int) -> LinkLanding:
        """在确认原轮次取得票据后，按当时的序列种类决定反馈归属。"""
        plan = self.sequence.plan
        return LinkLanding(ticket, plan.command_id, inspection=self.sequence.kind == "inspection", origin=plan.origin)


@dataclass(frozen=True)
class HangarCheck:
    sequence: FlightSequence
    snapshot: VehicleSnapshot

    def resolve(self, *, in_hangar: bool, mode: str) -> Action | Complete | None:
        """沿用仿真库外完成规则，实机仍须满足机库阈值。"""
        if not in_hangar and mode != "simulation":
            return None
        if self.sequence.kind == "abnormal" and self.snapshot.vehicle_abnormal:
            return Action.CLEAR_ABNORMAL
        return Complete("已降落且位于机库阈值内")


class TaskSignal(Enum):
    """输出顺序与交互时机均属于业务语义，外部负责执行。"""

    BLOCK_STANDBY = auto()
    RELEASE_STANDBY = auto()


@dataclass(frozen=True)
class RouteInvalidated:
    reason: str


@dataclass(frozen=True)
class RouteStaged:
    command: UpstreamCommand
    route: AdaptedRoute


@dataclass(frozen=True)
class WaypointsStopped:
    summary: str


@dataclass(frozen=True)
class LinkLanding:
    """上位机降落状态关联。仅组合巡检的首次关联失败需要终结 0D。"""

    ticket: int
    command_id: str
    rebind: bool = False
    inspection: bool = False
    origin: CommandOrigin | None = None


@dataclass(frozen=True)
class Landed:
    sequence: FlightSequence


@dataclass(frozen=True)
class SequenceEnded:
    kind: str
    ticket: int | None
    reason: str
    aborted: bool


@dataclass(frozen=True)
class UnresolvedCommand:
    """只结束本地跟踪，不向机载或上位机投影命令终态。"""

    command: str
    ticket: int
    reason: str


Notice = (Failure | TaskSignal | RouteInvalidated | RouteStaged | WaypointsStopped
          | LinkLanding | Landed | SequenceEnded | UnresolvedCommand)


class StationTask:
    """拥有一个窗口的命令生命周期；所有变更都在同一事件线程完成。"""

    def __init__(self) -> None:
        self._commands = CommandState()
        # 航点已有独立的进度票；其他互锁只认最近一次提交，允许 LAND 反复重绑。
        self._pending_tickets: dict[str, int] = {}
        self._sequence: FlightSequence | None = None
        self._abnormal_return_latched = False
        self._inspection = Inspection()

    @property
    def sequence(self) -> FlightSequence | None:
        return self._sequence

    @property
    def inspecting(self) -> bool:
        return self._sequence is not None and self._sequence.kind == "inspection"

    @property
    def inspection(self) -> InspectionState:
        return self._inspection.state

    def replace_route(self) -> Iterator[Notice]:
        """先终结旧 02，再撤销执行副本。新 02 适配失败也不能回退。"""
        yield from self.fail("航线已被替换", "收到新的 02 航线")
        self._inspection.invalidate("本轮航线尚未成功适配，请重新下发 02")

    def adaptation_failed(self, reason: str) -> Iterator[Notice]:
        """保留失败原因供 03 拒绝，同时停用原工作区副本。"""
        self._inspection.invalidate(reason)
        yield RouteInvalidated(reason)

    def invalid_replacement(self, rejected: RejectedRoute) -> Iterator[Notice]:
        """新 02 解析失败也撤销本来源的旧副本，不能借编辑表回退或打断在途巡检。"""
        staged = self.inspection.command
        if self.inspecting or (staged and staged.origin != rejected.origin):
            return
        yield from self.replace_route()
        yield from self.adaptation_failed(rejected.reason)

    def route_staged(self, command: UpstreamCommand, route: AdaptedRoute) -> Iterator[Notice]:
        """编辑表已替换。绑定 02 原始点号后先投影工作区，再锁定待机。"""
        self._inspection.stage(command, route)
        yield RouteStaged(command, route)
        yield TaskSignal.BLOCK_STANDBY

    def editor_synced(self, source: int | AdaptedRoute) -> None:
        """表格修改默认按本地点数编号；03 切换执行副本后再恢复其业务映射。"""
        if isinstance(source, int):
            self._inspection.local_order(source)
        else:
            self._inspection.use_route(source)

    def editor_changed(self, detail: str) -> Iterator[Notice]:
        """手动修改保留当前表格，但 03 必须重新接收业务身份映射。"""
        state = self._inspection.state
        if state.route is None:
            return
        if state.command and state.command.command_no == "02":
            yield from self.fail("航线已被修改", detail)
        self._inspection.invalidate("本地航点已编辑，原上位机点号和照片映射已失效")
        yield RouteInvalidated("点号及照片映射已失效")

    def begin_inspection(self, command: UpstreamCommand, plan: ExecutionPlan) -> FlightSequence:
        """起飞确认之前，03 接手本轮失败归属及执行副本。"""
        self._inspection.execute(command)
        self._sequence = FlightSequence("inspection", "takeoff", plan)
        return self._sequence

    def begin_return(self, kind: str, plan: ExecutionPlan) -> FlightSequence:
        self._sequence = FlightSequence(kind, "waypoints_pending", plan)
        return self._sequence

    def prepare_waypoints(self, sequence: FlightSequence) -> WaypointRequest | None:
        """直接返航和自动进段使用同一个入口，先锁定提交阶段再允许外部刷新。"""
        if self._sequence is not sequence:
            return None
        sequence.begin_waypoints()
        return WaypointRequest(sequence, returning=sequence.kind != "inspection")

    def advance(
        self, snapshot: VehicleSnapshot, gates: FlightGates, *, countdown: bool, now: float,
    ) -> WaypointRequest | LandingRequest | HangarCheck | Complete | None:
        """同一刷新至多交付一次操作，请求携带原轮次供嵌套刷新后的票据核对。"""
        sequence = self._sequence
        if sequence is None:
            return None
        step = sequence.drive(snapshot, gates, countdown=countdown, now=now)
        if step is Action.WAYPOINTS:
            return self.prepare_waypoints(sequence)
        if step is Action.LAND:
            return LandingRequest(sequence)
        if step is Action.CHECK_HANGAR:
            return HangarCheck(sequence, snapshot)
        return step

    def abnormal_clear_queued(self, sequence: FlightSequence, ticket: int) -> None:
        """保留已有顺序，先登记名称互锁，再把异常清除票交给发起轮次。"""
        self.queued("clear_abnormal", ticket)
        sequence.clearing_abnormal(ticket)

    def standby_delay_read(self, landed: Landed, *, now: float, delay: float) -> None:
        """可靠落地已移交巡检，读取延时策略和时钟后只更新原轮次。"""
        landed.sequence.wait_until(now + delay)

    def submitted(self, sequence: FlightSequence, ticket: int | None) -> Abort | Submission:
        """确认和排队都可能触发嵌套刷新。即使两轮计划相同，也只能由原轮认领。"""
        if self._sequence is not sequence:
            return Submission.SUPERSEDED
        return sequence.submitted(ticket) or Submission.QUEUED

    def sequence_result(self, result: object) -> Iterator[Notice]:
        """命令结果投影后交给当前轮。可靠落地先移交媒体、清票，再读取延时策略。"""
        sequence = self._sequence
        if sequence is None:
            return
        step = sequence.result(result)
        if isinstance(step, Abort):
            yield from self.abort(step.reason)
        elif isinstance(step, Complete):
            yield from self.complete(step.reason)
        elif step is Action.LANDED:
            if sequence.kind == "inspection":
                self._inspection.finish()
            sequence.landed()
            yield Landed(sequence)

    def land_queued(self, ticket: int, *, manual: bool, rebind: bool) -> Iterator[Notice]:
        """手动降落接管巡检，但已有 LAND 时仅重绑新票，继续原组合。"""
        sequence = self._sequence
        if manual and (sequence is None or sequence.phase != "land"):
            yield from self.interrupt("地面站手动接管", "人工降落")
        if rebind and sequence is not None and sequence.phase == "land":
            sequence.rebind_landing(ticket)
            yield LinkLanding(ticket, sequence.plan.command_id, rebind=True, origin=sequence.plan.origin)

    def landing_requested(
        self, command: UpstreamCommand, ticket: int, *, session: WaypointSession | None = None,
    ) -> Iterator[Notice]:
        """紧急降落继续跟踪至待机；普通降落在关联后即解除组合。"""
        yield from self.interrupt("降落指令接管", f"上位机命令 {command.command_no}")
        yield LinkLanding(ticket, command.command_id, origin=command.origin)
        if command.action is UpstreamAction.EMERGENCY_LAND:
            yield TaskSignal.BLOCK_STANDBY
            plan = ExecutionPlan(
                command_id=command.command_id, client_no=command.client_no, flight_type=command.flight_type,
                station_url=command.station_url, session=session,
            )
            self._sequence = FlightSequence("emergency", "land", plan, ticket=ticket)
        else:
            self._sequence = None
            yield TaskSignal.RELEASE_STANDBY

    def clear_alarm(self) -> None:
        self._abnormal_return_latched = False

    def abnormal_handled(self) -> bool:
        """仿真异常可接手正在执行的返航或紧急降落，不覆盖在途票。"""
        seq = self._sequence
        if seq is not None and seq.kind in {"return", "low_power", "emergency"}:
            seq.mark_abnormal()
            self._abnormal_return_latched = True
        return self._abnormal_return_latched

    def abnormal_in_hangar(self, detail: str, *, session: WaypointSession | None = None) -> Iterator[Notice]:
        yield TaskSignal.BLOCK_STANDBY
        yield from self.interrupt("飞行器异常", detail)
        self._sequence = FlightSequence("abnormal", "standby", ExecutionPlan(session=session))
        self._abnormal_return_latched = True

    def return_submitted(self, kind: str, sequence: FlightSequence) -> bool:
        """原有刷新完成后再判断是否已成功取得票据。"""
        if kind == "abnormal" and sequence.ticket is not None:
            self._abnormal_return_latched = True
        return sequence.ticket is not None

    def _report(self, failure: Failure | None) -> Iterator[Notice]:
        """先让调用方尝试上报，再按此刻是否仍有组合决定解锁。"""
        if failure is None:
            return
        yield failure
        if failure.interrupt and self._sequence is None:
            yield TaskSignal.RELEASE_STANDBY

    def reject(self, command: UpstreamCommand, detail: str) -> Iterator[Notice]:
        yield from self._report(self._inspection.reject(command, detail))

    def fail(self, summary: str, detail: str) -> Iterator[Notice]:
        yield from self._report(self._inspection.fail(summary, detail))

    def interrupt(self, summary: str, detail: str) -> Iterator[Notice]:
        """接管只终止巡检编排，不向飞控发操作，也不影响已落地的媒体任务。"""
        if self._inspection.state.command is None:
            return
        sequence = self._sequence
        yield from self.fail(summary, detail)
        if sequence and sequence.kind == "inspection" and sequence.phase != "standby":
            if sequence.phase == "waypoints" and self.interrupt_waypoints(sequence.ticket):
                yield WaypointsStopped(summary)
            elif (sequence.phase in ("takeoff", "land") and sequence.ticket is not None
                  and self._pending_tickets.get(sequence.phase) == sequence.ticket):
                # 06/07 先排入新的 LAND，再终结旧巡检，不能按名称释放新票。
                self.discard(sequence.phase)
            yield from self.abort(detail)

    def observe(
        self, snapshot: VehicleSnapshot, *, session: WaypointSession | None = None,
    ) -> Iterator[Notice]:
        """由调用方先投影可靠终态，再处理可能永远没有终态的中断。"""
        command = self._inspection.state.command
        if command is None:
            return
        phase = self._sequence.phase if self.inspecting else None
        reason = interruption_reason(snapshot, phase)
        if (not reason and command.command_no == "02" and command.received_session is not None
                and session is not None and command.received_session != session):
            reason = "飞行会话或持权已变化", "原航线授权已失效，请重新下发 02"
        if reason is not None:
            # 断联可能先于清理完成。巡检接管会释放当前票，需在此处保留身份。
            sequence = self._sequence
            offline = not snapshot.onboard_available or not snapshot.connected
            unresolved = None
            if offline and sequence is not None and sequence.ticket in self.pending_tickets:
                unresolved = UnresolvedCommand(sequence.phase, sequence.ticket, reason[0])
            yield from self.interrupt(*reason)
            if unresolved is not None:
                yield unresolved

    def abort(self, reason: str) -> Iterator[Notice]:
        """先消费失败归属，再清除当前轮次、解锁待机并通知界面。"""
        sequence = self._sequence
        if sequence and sequence.kind == "inspection":
            yield from self.fail(failure_summary(reason, sequence.phase), reason)
        yield from self._end(sequence, reason, aborted=True)

    def complete(self, reason: str) -> Iterator[Notice]:
        yield from self._end(self._sequence, reason, aborted=False)

    def _end(self, sequence: FlightSequence | None, reason: str, *, aborted: bool) -> Iterator[Notice]:
        self._sequence = None
        yield TaskSignal.RELEASE_STANDBY
        yield SequenceEnded(
            sequence.kind if sequence else "upstream", sequence.ticket if sequence else None, reason, aborted,
        )

    def session_ended(self, summary: str, detail: str) -> Iterator[Notice]:
        """清退本会话的本地待办，按原票归档未知，不推测机载结果。"""
        yield from self.fail(summary, detail)
        self._sequence = None
        self.clear_alarm()
        pending = dict(self._pending_tickets)
        if self._commands.waypoint_ticket is not None:
            pending["waypoints"] = self._commands.waypoint_ticket
        self.reset_commands()
        for command, ticket in pending.items():
            yield UnresolvedCommand(command, ticket, summary)

    @property
    def commands(self) -> CommandState:
        return self._commands

    @property
    def pending_tickets(self) -> tuple[int, ...]:
        """只向读者提供当前未决票号，不暴露可修改的命令索引。"""
        waypoint = self._commands.waypoint_ticket
        tickets = tuple(self._pending_tickets.values())
        return tickets if waypoint is None else (*tickets, waypoint)

    def queued(self, command: str, ticket: int | None = None) -> None:
        """先锁定操作。航点面板排队提示完成后才绑定新票。"""
        if ticket is not None:
            self._pending_tickets[command] = ticket
        state = self._commands
        self._commands = replace(
            state, pending=state.pending | {command},
            waypoint_running=state.waypoint_running or command == "waypoints",
        )

    def discard(self, command: str) -> None:
        """结束名称互锁，不推断已收到当前航点终态。"""
        self._pending_tickets.pop(command, None)
        self._commands = replace(self._commands, pending=self._commands.pending - {command})

    def bind_waypoints(self, ticket: int) -> None:
        self._commands = replace(self._commands, waypoint_ticket=ticket)

    def receive(self, result: CommandResult) -> bool:
        """旧票仍推进事件游标，但不能解锁新票或覆盖当前提示。"""
        state = self._commands
        if result.command == "waypoints":
            current = result.ticket == state.waypoint_ticket
        else:
            current = self._pending_tickets.get(result.command, result.ticket) == result.ticket
            # 界面显式互锁的操作清退后，不再用旧票覆盖重连提示。方向和悬停不加锁。
            if result.command in {"takeoff", "land", "navigation_mode", "avoidance_backend", "reboot_fcu", "clear_abnormal"}:
                current = current and result.command in state.pending
        if current and result.final:
            self._pending_tickets.pop(result.command, None)
        self._commands = replace(
            state,
            last_result_sequence=max(state.last_result_sequence, result.sequence),
            pending=state.pending - {result.command} if current and result.final else state.pending,
        )
        return current

    def finish_waypoints(self, ticket: int) -> bool:
        """终态已投影后清理运行标记，只有原票仍匹配才填满进度。"""
        matched = self._commands.waypoint_ticket == ticket
        self._commands = replace(self._commands, waypoint_running=False, waypoint_ticket=None)
        return matched

    def interrupt_waypoints(self, ticket: int | None) -> bool:
        """巡检被接管时只清理同一张票，后续迟到结果不得替新任务解锁。"""
        if ticket != self._commands.waypoint_ticket:
            return False
        self._commands = replace(
            self._commands, pending=self._commands.pending - {"waypoints"},
            waypoint_running=False, waypoint_ticket=None,
        )
        return True

    def reset_commands(self) -> None:
        """清理本地待办和票据，保留同一客户端的结果游标。"""
        self._pending_tickets.clear()
        self._commands = CommandState(last_result_sequence=self._commands.last_result_sequence)
