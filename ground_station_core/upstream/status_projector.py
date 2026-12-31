"""把地面站权威快照与命令结果投影为上位机协议状态。"""

from __future__ import annotations

import math
import threading
import time
from collections import deque
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field
from pathlib import PurePosixPath
from typing import Any

from ..config import HARDWARE_LOW_VOLTAGE
from ..event_log import EventLog
from ..ground_media_reader import processed_download
from ..models import (
    CommandResult,
    FlightMode,
    VehicleSnapshot,
    VideoCaptureEvent,
    VideoServiceSnapshot,
)
from ..waypoint_io import WaypointCollection, normalize_waypoint
from .models import CommandOrigin, SimulationCapture, UpstreamStandbyPolicy
from .protocol import make_status
from .simulation_media import SampleFiles

# 这些状态已明确不能交付处理文件；传输 retry 仍可恢复，继续等待。
MEDIA_FAILURE_STATES = frozenset({"error", "processing_error", "deleted", "missing"})
# 兼容现有 CommandResult 线格式。旧端没有本票回读进度时，仅凭可靠成功终态确认。
_LAND_CONFIRMED = "飞控已回读 LAND，等待落地和解除武装"
# guided_interfaces/VideoCapture。现场本地航线可能没有照片号，隔离巡检只认上位机抓拍。
_GCS_CAPTURE = 1
_UPSTREAM_CAPTURE = 2


@dataclass
class _MissionState:
    """一轮上位机巡检的飞行进度、抓拍身份及待交付媒体。"""

    ticket: int
    kind: str
    point_indexes: tuple[int, ...]
    origin: CommandOrigin
    waypoints: WaypointCollection | None = None
    source_id: str = ""
    lease_generation: int = 0
    aircraft_id: str = ""
    command_id: str = ""
    simulation_session: str = ""
    photo_nos: tuple[str, ...] = ()
    sample_files: SampleFiles | None = None
    # 隔离区原票与宿主请求号不同，抓拍序号在本轮内唯一。
    onboard_ticket: int = 0
    capture_sequences: set[int] = field(default_factory=set)
    simulated_photos: dict[int, str] = field(default_factory=dict)
    started: bool = False
    reported_points: int = 0
    completed_points: int = 0
    captures: dict[int, VideoCaptureEvent] = field(default_factory=dict)
    flight_completed: bool = False
    landing_completed: bool = False
    media_error: str = ""
    delivery_started_at: float | None = None
    media_paused_at: float | None = None
    completion_payload: dict[str, str] | None = None
    delivery_failed: bool = False
    capture_failed: bool = False
    failed_photos: set[int] = field(default_factory=set)
    # 抓拍回执可晚于落地。每个待核点按照片号、可选抓拍序列各保留一份候选。
    pending_photo_failures: dict[int, dict[tuple[str, str | None], Mapping[str, Any]]] = field(default_factory=dict)

    @property
    def awaiting_media(self) -> bool:
        """已选定视频的 08 若尚未入队，暂停期间收到的失败仍需在恢复后结算。"""
        return self.completion_payload is None or (
            self.media_paused_at is not None and not self.delivery_failed
            and (self.capture_failed or bool(self.pending_photo_failures))
        )


class UpstreamStatusProjector:
    """用锁保护 GUI 飞行事件与后台地面媒体快照，发送独立 JSON 副本。"""

    # 遥测上报周期；实机电压阈值与起飞门控共用，仿真不触发低电量动作。
    TELEMETRY_PERIOD_SECONDS = 1.0

    def __init__(
        self,
        client_no: Callable[[], str],
        emit: Callable[[Mapping[str, Any]], bool],
        event_log: EventLog,
        standby_policy: UpstreamStandbyPolicy | None = None,
        *,
        emit_to: Callable[[Mapping[str, Any], CommandOrigin], bool] | None = None,
        fail_delivery: Callable[[Mapping[str, Any]], None] | None = None,
        simulation_media: Any = None,
    ) -> None:
        """维护飞行边沿与独立地面媒体记录，不执行网络请求。"""
        self._client_no = client_no
        self._simulation_media = simulation_media
        self._flight_type = 0
        self._landing_command_id = ""
        self._landing_origin: CommandOrigin | None = None
        self._emit = emit
        self._emit_to = emit_to
        self._events = event_log
        self._standby_policy = standby_policy or UpstreamStandbyPolicy()
        self._lock = threading.RLock()
        self._last_telemetry_at = 0.0
        self._low_power_reported = False
        self._mission: _MissionState | None = None
        self._landing_ticket: int | None = None
        self._landing_progress: CommandResult | None = None
        self._landing_reported = False
        self._pending_landings: deque[tuple[str, CommandOrigin]] = deque()
        self._standby_blocked = False
        self._standby_reported = False
        self._generic_state_notice_logged = False
        self._ground_media_enabled = True
        self._media_records: tuple[Mapping[str, Any], ...] = ()
        self._has_delivery_policy = False
        self._has_failed_images = False
        self._media_error = ""
        self._video_error = ""
        self._completed_missions: list[_MissionState] = []
        self._photo_missions: list[_MissionState] = []
        self._fail_delivery = fail_delivery
        # 从可靠落地终态开始计时；媒体中心配置可覆盖默认十分钟。
        self._delivery_timeout_seconds = 600.0

    @property
    def standby_policy(self) -> UpstreamStandbyPolicy:
        """返回面板和组合动作共用的不可变待机策略。"""
        return self._standby_policy

    def block_standby(self) -> None:
        """任务下发或执行期间禁止意外发送 01。"""
        with self._lock:
            self._standby_blocked = True
            self._standby_reported = False

    def release_standby(self) -> None:
        """组合动作完成后重新允许入库待机边沿。"""
        with self._lock:
            self._standby_blocked = False

    def is_in_hangar(self, snapshot: VehicleSnapshot) -> bool:
        """用当前可配 XYZ 阈值判定飞行器是否位于机库。"""
        policy = self._standby_policy
        return snapshot.local_position_valid and all(
            math.isfinite(value)
            for value in (snapshot.x, snapshot.y, snapshot.z)
        ) and (
            abs(snapshot.x) < policy.x_tolerance_meters
            and abs(snapshot.y) < policy.y_tolerance_meters
            and abs(snapshot.z) < policy.z_tolerance_meters
        )

    def report_waypoints_staged(self, command_id: str = "", *, origin: CommandOrigin | None = None) -> bool:
        """GUI 已成功替换航点后发送一次 02 状态。"""
        return self._send("02", command_id=command_id, origin=origin)

    def begin_mission(
        self,
        ticket: int,
        kind: str,
        point_indexes: tuple[int, ...],
        *,
        source_id: str = "",
        lease_generation: int = 0,
        aircraft_id: str = "",
        command_id: str = "",
        waypoints: WaypointCollection | None = None,
        origin: CommandOrigin | None = None,
        simulation_session: str = "",
        photo_nos: tuple[str, ...] = (),
        sample_files: SampleFiles | None = None,
    ) -> None:
        """冻结票据、点号与点位类型，隔离巡检还须明确会话、抓拍映射和授权。"""
        points = None if waypoints is None else tuple(normalize_waypoint(point) for point in waypoints)
        if points is not None and len(points) != len(point_indexes):
            raise ValueError("上位机任务点位类型数量必须与点号数量一致")
        with self._lock:
            if simulation_session and kind == "inspection":
                origin = origin or CommandOrigin("", self._client_no(), 1)
                if origin.flight_type != 1 or not source_id or lease_generation <= 0 or ticket <= 0:
                    raise ValueError("隔离巡检缺少有效的仿真来源、票据或持权代次")
                if points is None or len(photo_nos) != len(points):
                    raise ValueError("隔离巡检必须逐点绑定航点类型与照片号")
                # 已确认的 07 在独立队列中保留，旧 LAND 票不能结算新一轮。
                self._landing_ticket = None
            self._mission = _MissionState(
                ticket=int(ticket),
                kind=str(kind),
                point_indexes=tuple(point_indexes),
                waypoints=points,
                source_id=source_id,
                lease_generation=lease_generation,
                aircraft_id=aircraft_id,
                origin=origin or CommandOrigin("", self._client_no(), self._flight_type),
                command_id=command_id,
                simulation_session=simulation_session,
                photo_nos=tuple(photo_nos),
                sample_files=sample_files,
            )

    def begin_landing(self, ticket: int, command_id: str = "", *, origin: CommandOrigin | None = None) -> None:
        """记录降落票，重发不能沿用旧票的请求或回读证据。"""
        with self._lock:
            mission = self._mission
            if mission and mission.simulation_session and mission.kind == "inspection":
                if (not mission.flight_completed or ticket <= 0
                        or (origin is not None and origin != mission.origin)
                        or (command_id and command_id != mission.command_id)):
                    raise ValueError("隔离巡检降落关联与已完成的航点任务不符")
                command_id, origin = mission.command_id, mission.origin
            self._landing_ticket = int(ticket)
            self._landing_command_id = command_id
            self._landing_origin = origin or CommandOrigin("", self._client_no(), self._flight_type)
            self._landing_progress = None
            self._landing_reported = False

    def observe_vehicle(
        self,
        snapshot: VehicleSnapshot,
        connection_mode: str,
        *,
        now: float | None = None,
        can_takeoff: bool = False,
    ) -> bool:
        """投影任务/待机边沿和 1 Hz 遥测，返回低电量返航需求。"""
        if connection_mode not in {"simulation", "hardware"}:
            return False
        current_time = time.monotonic() if now is None else float(now)
        with self._lock:
            self._flight_type = int(connection_mode == "simulation")
            if not self._generic_state_notice_logged:
                # TODO(上位机通用状态): 协议未给飞控/控制权变化独立编号；
                # 现阶段只发送表 2 中有确定映射的任务状态与遥测。
                self._events.info(
                    "upstream",
                    "飞控与控制权变化当前没有独立状态编号；仅上报已定义的任务状态和遥测",
                )
                self._generic_state_notice_logged = True
            self._observe_mission(snapshot)
            if (
                self._landing_ticket is not None
                and not self._landing_reported
                and self._landing_origin is not None
                and self._flight_type == self._landing_origin.flight_type
                # RUNNING 也可能只表示请求中，必须核对本来源当前活动票和 FCU。
                and self._landing_progress is not None
                and self._landing_progress.source_id == snapshot.lease_owner
                and snapshot.onboard_available and snapshot.connected and snapshot.armed
                and snapshot.lease_active and snapshot.control_authority and not snapshot.endpoint_conflict
                and snapshot.active_command_identity == (
                    self._landing_progress.source_id, self._landing_progress.lease_generation, self._landing_ticket,
                )
                and snapshot.active_mode is FlightMode.LAND
                and snapshot.autopilot_mode == "LAND"
            ):
                self._confirm_landing()
            self._flush_landing()
            self._finish_completed_mission()
            low_power_return_required = False
            if (
                current_time - self._last_telemetry_at
                >= self.TELEMETRY_PERIOD_SECONDS
            ):
                self._last_telemetry_at = current_time
                low_power_return_required = self._send_telemetry(
                    snapshot, connection_mode
                )
            if snapshot.armed or snapshot.vehicle_abnormal:
                self._standby_reported = False
            if (
                can_takeoff
                and not self._standby_blocked
                and not self._standby_reported
                and (connection_mode == "simulation" or self.is_in_hangar(snapshot))
                and self._send("01")
            ):
                self._standby_reported = True
            return low_power_return_required

    def connection_restored(self) -> None:
        """重试尚未入队的业务状态，01 仍由下一帧权威状态重新确认。"""
        with self._lock:
            self._standby_reported = False
            self._flush_landing()
            self._flush_media()

    def _confirm_landing(self) -> None:
        """已经确认的 07 独立保留原站和命令 ID，重发或重连不覆盖。"""
        if not self._landing_reported and self._landing_origin is not None:
            self._pending_landings.append((self._landing_command_id, self._landing_origin))
            self._landing_reported = True

    def _flush_landing(self) -> None:
        """入队失败时保留已经核实的 07，等待重连。"""
        while self._pending_landings:
            command_id, origin = self._pending_landings[0]
            if not self._send("07", command_id=command_id, origin=origin):
                return
            self._pending_landings.popleft()

    def observe_result(self, result: CommandResult) -> None:
        """用同一可靠终态驱动 GUI 完成态与上位机 08，杜绝推测完成。"""
        with self._lock:
            mission = self._mission
            # 本地拒绝可能没有机载身份，成功终态必须与本轮授权完全一致。
            if (mission and mission.simulation_session
                    and (result.success or result.source_id or result.lease_generation)
                    and (result.source_id, result.lease_generation) != (mission.source_id, mission.lease_generation)):
                return
            if result.command == "land" and result.ticket == self._landing_ticket:
                if (result.success and not result.final and result.source_id and result.lease_generation
                        and result.message == _LAND_CONFIRMED):
                    self._landing_progress = result
                if result.success and result.final:
                    self._confirm_landing()
                    self._flush_landing()
                if (
                    result.final
                    and result.success
                    and mission is not None
                    and mission.kind == "inspection"
                    and mission.flight_completed
                ):
                    # 飞行阶段结束；08仍等待本轮成品视频和点位回报。
                    mission.landing_completed = True
                    mission.delivery_started_at = time.monotonic()
                if result.final:
                    self._landing_ticket = None
                    if mission and mission.simulation_session and not result.success:
                        # 0D 由组合动作统一回报，接管后的降落不能再补 08。
                        self._mission = None
                self._finish_completed_mission()
                return

            if (
                result.command != "waypoints"
                or mission is None
                or result.ticket != mission.ticket
            ):
                return
            if result.success and not result.final and not mission.started:
                # 第一条可靠 RUNNING 表示机载已接收；模式快照通常会在随后一帧确认。
                return
            if not result.final:
                return
            if result.success:
                if mission.kind == "inspection":
                    mission.flight_completed = True
                    self._advance_points(mission, len(mission.point_indexes))
                else:
                    self._mission = None
            else:
                self._events.warn(
                    "upstream",
                    f"上位机触发的航点任务未完成，不发送 08：{result.message}",
                )
                self._mission = None

    def observe_video_status(self, snapshot: VideoServiceSnapshot) -> None:
        """本地记录任务期间的视频故障，机载路径不作为生产环境下载入口。"""
        with self._lock:
            if self._flight_type == 1 or (self._mission is None and not self._completed_missions):
                return
            error = snapshot.last_error or ("视频服务不可用" if not snapshot.service_available else "")
            if error and error != self._video_error:
                self._events.error("upstream", f"巡检视频服务：{error}")
            self._video_error = error

    def set_ground_media_enabled(self, enabled: bool) -> None:
        """暂停时丢弃现场目录。重新启用只允许读取，旧任务等新目录到达再继续。"""
        with self._lock:
            self._ground_media_enabled = enabled
            if enabled:
                return
            self._media_records = ()
            self._has_delivery_policy = self._has_failed_images = False
            self._media_error = ""
            now = time.monotonic()
            for mission in (self._mission, *self._completed_missions, *self._photo_missions):
                if mission and mission.origin.flight_type == 0 and mission.media_paused_at is None:
                    mission.media_paused_at = now

    def observe_ground_media(
        self, records: tuple[Mapping[str, Any], ...], error: str = ""
    ) -> None:
        """接收后台目录，按巡检顺序发送可通过FTP下载的最终结果。"""
        with self._lock:
            if not self._ground_media_enabled:
                return
            # 成功读取空库也有 delivery_policy。读失败的空回调不能解除暂停。
            if records:
                now = time.monotonic()
                for mission in (self._mission, *self._completed_missions, *self._photo_missions):
                    if mission is None or mission.media_paused_at is None:
                        continue
                    if mission.delivery_started_at is not None:
                        # 保留暂停前已消耗的等待时间，不把仿真和等待目录恢复计入超时。
                        started = max(mission.media_paused_at, mission.delivery_started_at)
                        mission.delivery_started_at += now - started
                    mission.media_paused_at = None
                    for index in mission.pending_photo_failures.keys() & mission.captures.keys():
                        self._confirm_photo_failure(mission, index)
            self._flush_landing()
            self._media_records = records
            # 可读目录中的全局告警也可能来自其他航次，由通信服务单独报告。
            self._media_error = "" if records else error
            self._has_delivery_policy = False
            self._has_failed_images = False
            for record in records:
                if record.get("kind") == "delivery_policy":
                    self._has_delivery_policy = True
                    try:
                        seconds = float(record.get("delivery_timeout_seconds", 600.0))
                        self._delivery_timeout_seconds = (
                            seconds if math.isfinite(seconds) and seconds > 0.0 else 600.0
                        )
                    except (TypeError, ValueError):
                        self._delivery_timeout_seconds = 600.0
                elif record.get("kind") == "image" and str(record.get("state")) in MEDIA_FAILURE_STATES:
                    self._has_failed_images = True
            # 排队等前轮时记住失败候选，到点前同一抓拍也可能出现可用备份。
            for mission in (self._mission, *self._completed_missions):
                if (mission is not None and mission.kind == "inspection"
                        and mission.reported_points < len(mission.point_indexes)
                        and (self._has_failed_images or mission.pending_photo_failures)):
                    self._check_photo_failures(mission)
            self._flush_media()

    def _flush_media(self) -> None:
        """隔离会话没有现场目录轮询，重连也要能独立补发 09 和终态。"""
        if self._mission is not None:
            self._report_points(self._mission)
        for mission in tuple(self._photo_missions):
            self._report_points(mission)
            if mission.reported_points >= len(mission.point_indexes):
                self._photo_missions.remove(mission)
        self._flush_completed_missions()

    def observe_simulation_capture(self, event: SimulationCapture) -> None:
        """只接受隔离区已做票据映射的机载抓拍，按本轮业务顺序投影。"""
        if (not event.session_id or event.kind != _UPSTREAM_CAPTURE
                or event.mission_sequence <= 0 or event.sequence <= 0):
            return
        with self._lock:
            index = event.waypoint_index
            missions = (self._mission, *reversed(self._completed_missions), *reversed(self._photo_missions))
            mission = next((item for item in missions if (
                item is not None and item.kind == "inspection"
                and item.simulation_session == event.session_id and item.ticket == event.ticket
                and item.source_id == event.source_id and item.lease_generation == event.lease_generation
            )), None)
            if (mission is None or mission.delivery_failed
                    or mission.onboard_ticket not in (0, event.mission_sequence)
                    or mission.waypoints is None or not 1 <= index <= len(mission.waypoints)
                    or not mission.waypoints[index - 1].is_inspection
                    or event.photo_no != mission.photo_nos[index - 1]
                    or event.sequence in mission.capture_sequences or index in mission.simulated_photos):
                return
            mission.onboard_ticket = event.mission_sequence
            mission.capture_sequences.add(event.sequence)
            # 乱序到达也只在首次抓拍时取图，缺项不能因较早的点还没回报而漏过结算。
            mission.simulated_photos[index] = mission.sample_files.photo_path() if mission.sample_files else ""
            self._photo_failed(mission, index, self._point_media(mission, index))
            self._advance_points(mission, index)
            if mission.reported_points == len(mission.point_indexes) and mission in self._photo_missions:
                self._photo_missions.remove(mission)
            self._finish_completed_mission()

    def observe_video_capture(self, event: VideoCaptureEvent) -> None:
        """按任务与 1-based 航点索引关联真实截图结果，乱序结果可先缓存。"""
        with self._lock:
            index = event.waypoint_index
            missions = [self._mission, *reversed(self._completed_missions),
                        *reversed(self._photo_missions)]
            mission = next((item for item in missions if (
                item is not None and item.kind == "inspection" and not item.simulation_session
                and (self._ground_media_enabled or item.media_paused_at is not None)
                and event.mission_sequence == item.ticket
                and event.lease_generation == item.lease_generation
                and (not item.source_id or event.source_id == item.source_id)
                and 1 <= index <= len(item.point_indexes)
                and (item.waypoints is None or item.waypoints[index - 1].is_inspection)
            )), None)
            if mission is None:
                return
            # 切换期间不能认领无来源的旧票。无照片号的本地航线仍有真实到点抓拍。
            if mission.media_paused_at is not None and (
                not mission.source_id or not mission.lease_generation or event.command_sequence <= 0
                or event.kind not in (_GCS_CAPTURE, _UPSTREAM_CAPTURE)
                or (event.kind == _GCS_CAPTURE and event.photo_no)
            ):
                return
            # 失败回执缺号不能作为拍摄成功处理，明确给出的其他照片号则不属于本轮。
            if mission.photo_nos and (
                event.kind != _UPSTREAM_CAPTURE or index > len(mission.photo_nos)
                or (event.photo_no != mission.photo_nos[index - 1] and (event.success or event.photo_no))
            ):
                return
            mission.captures[index] = event
            if not event.success:
                mission.capture_failed = True
                self._events.warn("upstream", f"巡检点 {index} 抓拍失败：{event.message}")
            if mission.media_paused_at is not None:
                # GUI 已推进游标，必须留下回执；目录失败候选、09 和结算留给恢复后的新目录。
                mission.completed_points = max(mission.completed_points, index)
                return
            if not mission.source_id:
                mission.source_id = event.source_id
                if self._has_failed_images and index <= mission.completed_points:
                    self._check_photo_failures(mission)
            self._confirm_photo_failure(mission, index)
            # 同源同任务的抓拍回执就是到点证据；组合点不能等校准完毕或索引推进。
            self._advance_points(mission, index)
            self._finish_completed_mission()

    def cancel_inspection(self) -> None:
        """0D 已接管当前飞行终态。已落地的其他轮次仍可独立交付。"""
        with self._lock:
            if self._mission and self._mission.kind == "inspection":
                if self._mission.simulation_session:
                    self._landing_ticket = None
                self._mission = None

    def finish_on_shutdown(self) -> None:
        """退出时不再有媒体轮询，为未完成交付的巡检生成终态。"""
        with self._lock:
            for mission in self._completed_missions:
                if mission.awaiting_media:
                    mission.delivery_failed = True
                    mission.completion_payload = {"reason": "地面站退出"}
            self._flush_completed_missions()

    def reset_runtime(self) -> None:
        """环境断开时丢弃飞行事件关联，不影响 WebSocket 独立连接。"""
        with self._lock:
            self._mission = None
            self._landing_ticket = None
            self._landing_reported = False
            self._landing_progress = None
            self._last_telemetry_at = 0.0
            self._low_power_reported = False
            self._standby_blocked = False
            self._standby_reported = False
            # 已完成任务仍可在飞机离线后收到地面媒体入库更新。

    def _observe_mission(self, snapshot: VehicleSnapshot) -> None:
        """按机载 current-target 索引计算已完成格数，与 GUI 采用同一规则。"""
        mission = self._mission
        if (mission is None or (mission.simulation_session and self._flight_type != 1)
                or snapshot.active_command_lease_generation != mission.lease_generation
                or (mission.lease_generation and snapshot.active_command_source_id != mission.source_id)):
            return
        if (
            snapshot.active_mode is FlightMode.WAYPOINT
            and snapshot.active_command_sequence == mission.ticket
            and not mission.started
        ):
            mission.started = self._send_mission(
                mission, "05" if mission.kind == "return" else "03"
            )
        if (not mission.started or snapshot.active_mode is not FlightMode.WAYPOINT
                or snapshot.active_command_sequence != mission.ticket):
            return
        if mission.kind != "inspection":
            return
        if mission.simulation_session:
            # 目标索引和校准状态均不能代替真实机载抓拍。
            self._report_points(mission)
            return
        completed = max(0, int(snapshot.waypoint_index) - 1)
        # 途中预检测即使见到正确 ID，也不能提前触发组合点的 09。
        if (snapshot.calibration_active and snapshot.tag_search_phase != "enroute"
                and mission.waypoints is not None
                and 1 <= snapshot.waypoint_index <= len(mission.waypoints)
                and mission.waypoints[snapshot.waypoint_index - 1].is_calibration):
            completed += 1
        self._advance_points(mission, min(completed, len(mission.point_indexes)))

    def _advance_points(self, mission: _MissionState, completed: int) -> None:
        """新增到点先复核目录失败，即使09暂被阻止；相同进度仍重试09。"""
        advanced = completed > mission.completed_points
        mission.completed_points = max(mission.completed_points, completed)
        if advanced and (self._has_failed_images or mission.pending_photo_failures):
            self._check_photo_failures(mission)
        self._report_points(mission)

    def _mission_records(self, mission: _MissionState) -> list[Mapping[str, Any]]:
        """用客户端身份和任务编号隔离多飞机、重启前后的同号任务。"""
        if mission.simulation_session or not mission.source_id:
            return []
        records = []
        conflicts = set()
        for record in self._media_records:
            metadata = record.get("metadata") or {}
            if not isinstance(metadata, Mapping):
                continue
            sequence = record.get("mission_sequence", metadata.get("mission_sequence"))
            # 旧目录无代次，只能匹配旧任务。双处标注不一致时也不得借用。
            generation = record.get("lease_generation", metadata.get("lease_generation", 0))
            owned = (str(metadata.get("source_id", "")) == mission.source_id
                     and str(generation) == str(mission.lease_generation)
                     and str(metadata.get("lease_generation", generation)) == str(generation))
            # 旧服务可能保留照片字段，却在同会话的交付决定中丢失持权代次。
            if (not owned and self._has_delivery_policy and mission.lease_generation
                    and record.get("kind") == "delivery" and record.get("session_id")):
                conflicts.add((str(record.get("aircraft_id")), str(record["session_id"])))
            if (
                owned
                and str(sequence) == str(mission.ticket)
                and (not mission.aircraft_id or record.get("aircraft_id") == mission.aircraft_id)
            ):
                records.append(record)
        if conflicts:
            return [r for r in records if r.get("kind") != "image"
                    or (str(r.get("aircraft_id")), str(r.get("session_id"))) not in conflicts]
        return records

    def _select_media(
        self, records: list[Mapping[str, Any]]
    ) -> Mapping[str, Any]:
        """优先使用可下载实时录像，重建仅作后备；原片不作为对外路径。"""
        processed = [r for r in records if r.get("variant") in {"experiment", "rebuilt"}]
        # 原片仅作上传/处理失败的状态来源，下载路径仍由 processed_download 限制。
        return max(processed or records, key=lambda r: (
            bool(processed_download(r)),
            r.get("variant") == ("experiment" if r.get("kind") == "video" else "rebuilt"),
            r.get("state") == "ready",
        ), default={})

    @staticmethod
    def _photo_identity(record: Mapping[str, Any]) -> tuple[str, str | None]:
        """兼容旧目录的嵌套照片号和缺省序列。"""
        metadata = record.get("metadata") or {}
        photo = record.get("photo_no", metadata.get("photo_no", ""))
        sequence = metadata.get("sequence")
        return str(photo), None if sequence is None else str(sequence)

    def _point_media(
        self, mission: _MissionState, index: int, mission_records: list[Mapping[str, Any]] | None = None,
    ) -> dict[str, Any]:
        """关联真实抓拍编号与地面处理结果，不信任机载本地路径。"""
        if mission.simulation_session or (mission.origin.flight_type == 1 and self._simulation_media is not None):
            # 一次到点只选择一次图片，重连重试不改变媒体身份。
            if index not in mission.simulated_photos:
                if mission.simulation_session:
                    return {"path": "", "state": "pending"}
                mission.simulated_photos[index] = self._simulation_media.photo_path()
            path = mission.simulated_photos[index]
            return {"path": path, "state": "ready" if path else "missing",
                    "pointNo": str(mission.point_indexes[index - 1]),
                    "error": "仿真测试图片不可用" if not path else ""}
        event = mission.captures.get(index)
        records = []
        if mission_records is None:
            mission_records = self._mission_records(mission)
        for record in mission_records:
            metadata = record.get("metadata") or {}
            if record.get("kind") != "image":
                continue
            waypoint = record.get("waypoint_index", metadata.get("waypoint_index"))
            if str(waypoint) != str(index):
                continue
            if event is not None:
                photo, sequence = self._photo_identity(record)
                if photo != event.photo_no or (sequence is not None and sequence != str(event.command_sequence)):
                    continue
            records.append(record)
        record = self._select_media(records)
        path = processed_download(record)
        state = str(record.get("state") or "pending")
        error = str(record.get("error") or "")
        if event is not None and not event.success and not path:
            state, error = "error", event.message
        return {
            "pointNo": str(mission.point_indexes[index - 1]),
            "photoNo": event.photo_no if event is not None else str(record.get("photo_no") or ""),
            "path": path, "state": state, "error": error,
            "directory": str(PurePosixPath(path).parent) + "/" if path else "",
        }

    def _check_photo_failures(self, mission: _MissionState) -> None:
        """独立于09顺序检查失败候选，仍用本轮抓拍身份和可用备份判定。"""
        if (mission.delivery_failed or mission.media_paused_at is not None or mission.simulation_session
                or (mission.origin.flight_type == 1 and self._simulation_media is not None)):
            return
        photos: dict[str, list[Mapping[str, Any]]] = {}
        for record in self._mission_records(mission):
            if record.get("kind") == "image":
                metadata = record.get("metadata") or {}
                index = record.get("waypoint_index", metadata.get("waypoint_index"))
                photos.setdefault(str(index), []).append(record)
        for index in range(mission.reported_points + 1, len(mission.point_indexes) + 1):
            if index in mission.failed_photos:
                continue
            if mission.waypoints is not None and not mission.waypoints[index - 1].is_inspection:
                continue
            records = photos.get(str(index), [])
            if not records:
                continue
            if index not in mission.captures:
                # 航点完成不能确认照片身份，先按抓拍分组，保留同次可用备份。
                if (index not in mission.pending_photo_failures
                        and not any(str(r.get("state")) in MEDIA_FAILURE_STATES for r in records)):
                    continue
                groups = {}
                for record in records:
                    groups.setdefault(self._photo_identity(record), []).append(record)
                candidates = mission.pending_photo_failures.get(index, {})
                # 首份失败快照内仍选可用备份。到点后只能由抓拍身份排除先前的失败。
                accept_backup = not candidates or index > mission.completed_points
                for key, group in groups.items():
                    candidate = self._select_media(group)
                    if (str(candidate.get("state")) in MEDIA_FAILURE_STATES
                            or (accept_backup and processed_download(candidate))):
                        candidates[key] = candidate
                if any(str(r.get("state")) in MEDIA_FAILURE_STATES for r in candidates.values()):
                    mission.pending_photo_failures[index] = candidates
                else:
                    mission.pending_photo_failures.pop(index, None)
                continue
            self._photo_failed(mission, index, self._point_media(mission, index, records))

    def _confirm_photo_failure(self, mission: _MissionState, index: int) -> None:
        """用迟到回执核实候选；直到终态仍无回执时沿用本轮点位匹配。"""
        candidates = mission.pending_photo_failures.pop(index, None)
        if candidates:
            media = self._point_media(mission, index, list(candidates.values()))
            self._photo_failed(mission, index, media)

    def _photo_failed(self, mission: _MissionState, index: int, media: Mapping[str, Any]) -> bool:
        """明确失败按本轮航点索引记录一次，细节只写本地日志。"""
        if media["path"] or media["state"] not in MEDIA_FAILURE_STATES:
            return False
        if index not in mission.failed_photos:
            mission.failed_photos.add(index)
            self._events.error(
                "upstream", f"巡检图片未交付 (ticket={mission.ticket}, "
                f"pointNo={media['pointNo']})：{media['error'] or media['state']}",
            )
        return True

    def _report_points(self, mission: _MissionState) -> None:
        """处理图可下载后按顺序发送旧协议09；明确失败仅保留本地日志。"""
        # 航点索引不变时仍可能等照片或重试09，只在没有待报点时跳过目录扫描。
        if mission.media_paused_at is not None or mission.reported_points >= mission.completed_points:
            return
        if mission.delivery_failed or any(
            record.get("kind") == "delivery" and record.get("state") == "failed"
            for record in self._mission_records(mission)
        ):
            return
        while mission.reported_points < mission.completed_points:
            index = mission.reported_points + 1
            if index in mission.pending_photo_failures:
                # 身份未定时不能越过该点，确认后仍须按点序发09。
                return
            if mission.waypoints is not None and not mission.waypoints[index - 1].is_inspection:
                # 普通/纯校准点不等图片，不选仿真媒体，也不发送巡检09。
                mission.reported_points += 1
                continue
            media = self._point_media(mission, index)
            if self._photo_failed(mission, index, media):
                mission.reported_points += 1
                continue
            if not media["path"]:
                return
            point = mission.point_indexes[index - 1]
            payload = {
                "pointNo": str(point), "pointName": f"巡检点位 {point}",
                "pointPic": media["path"],
            }
            if not self._send_mission(mission, "09", payload):
                return
            if mission.simulation_session:
                self._events.info(
                    "upstream", f"仿真样例图09已排队 (ticket={mission.ticket}, pointNo={point}, "
                    f"photoNo={mission.photo_nos[index - 1]})：{media['path']}",
                )
            mission.reported_points += 1

    def _finish_completed_mission(self) -> None:
        """结束飞行关联，将媒体交付留在独立的串行待处理队列。"""
        mission = self._mission
        if (mission is not None and mission.kind == "inspection"
                and mission.flight_completed and mission.landing_completed):
            self._completed_missions.append(mission)
            self._mission = None
        self._flush_completed_missions()

    def _flush_completed_missions(self) -> None:
        """每轮成品仅发送一次08，后续重建或目录变化不再补发。"""
        # 保持现场交付顺序，但暂停轮询的现场任务不能阻塞独立的仿真样例交付。
        field_blocked = False
        for mission in tuple(self._completed_missions):
            # 冻结终态仍按原站补发，未决现场任务不能因仿真刷新或重连而超时。
            if mission.media_paused_at is None:
                self._prepare_completed_media(mission)
            elif mission.awaiting_media:
                continue
            if field_blocked and not mission.simulation_session:
                continue
            if mission.completion_payload is not None and mission.media_paused_at is None:
                for index in tuple(mission.pending_photo_failures):
                    self._confirm_photo_failure(mission, index)
            self._report_points(mission)
            if not self._report_completed_media(mission):
                if not mission.simulation_session:
                    field_blocked = True
                continue
            self._completed_missions.remove(mission)
            if (not mission.delivery_failed
                    and mission.reported_points < len(mission.point_indexes)):
                self._photo_missions.append(mission)

    def _prepare_completed_media(self, mission: _MissionState) -> None:
        """冻结实时/后备成品或失败结果，终态与上位机在线状态无关。"""
        if mission.completion_payload is not None:
            return
        if mission.simulation_session or (mission.origin.flight_type == 1 and self._simulation_media is not None):
            if mission.simulation_session:
                files = mission.sample_files
                payload = files.completion_payload(required_photos=mission.simulated_photos.values()) if files else {}
            else:
                payload = self._simulation_media.completion_payload()
            if payload.get("videoPath") and payload.get("JPGPath"):
                mission.completion_payload = payload
            else:
                mission.delivery_failed = True
                mission.completion_payload = {"reason": "仿真媒体不可用"}
                missing = "、".join(
                    name for key, name in (("videoPath", "视频"), ("JPGPath", "图片")) if not payload.get(key)
                )
                self._events.error("upstream", f"仿真巡检缺少样例{missing}，结算为0D (ticket={mission.ticket})")
            return
        records = self._mission_records(mission)
        videos = [r for r in records if r.get("kind") == "video"]
        delivery = next((r for r in records if r.get("kind") == "delivery"), {})
        authoritative = self._has_delivery_policy and mission.lease_generation != 0
        if delivery or authoritative:
            # 旧服务可透传片段元数据却丢失交付代次，不能用该片段代替本轮交付决定。
            videos = [record for record in videos if (
                delivery.get("state") == "ready"
                and record.get("id") == delivery.get("record_id")
                and (not authoritative or (
                    delivery.get("record_id") and delivery.get("session_id") and delivery.get("aircraft_id")
                    and record.get("aircraft_id") == delivery["aircraft_id"]
                    and record.get("session_id") == delivery["session_id"]
                ))
            )]
        video = self._select_media(videos)
        video_path = processed_download(video)
        error = str(delivery.get("error") or self._media_error or video.get("error") or "")
        if error and error != mission.media_error:
            log = self._events.warn if video_path and video.get("state") == "incomplete" else self._events.error
            log("upstream", f"巡检媒体状态 (ticket={mission.ticket})：{error}")
        mission.media_error = error
        expired = (mission.delivery_started_at is not None
                   and time.monotonic() - mission.delivery_started_at >= self._delivery_timeout_seconds)
        # 后台已明确终结时，即使旧目录中仍有文件也不改变失败结果。
        failed = delivery.get("state") == "failed"
        if not failed and video_path:
            mission.completion_payload = {
                "videoPath": video_path,
                "JPGPath": str(PurePosixPath(video_path).parent) + "/",
            }
            if video.get("state") == "incomplete":
                self._events.warn("upstream", f"巡检实时录像不完整，仍交付08 (ticket={mission.ticket})：{error}")
        elif failed or expired:
            reason = error if failed else f"落地后等待视频超过 {self._delivery_timeout_seconds:g} 秒"
            mission.delivery_failed = True
            mission.completion_payload = {"reason": "录像交付失败" if failed else "录像交付超时"}
            self._events.error("upstream", f"巡检视频交付终止 (ticket={mission.ticket})：{reason}")
            if self._fail_delivery is not None:
                payload = {
                    "aircraft_id": mission.aircraft_id, "source_id": mission.source_id,
                    "mission_sequence": mission.ticket, "error": reason,
                }
                if mission.lease_generation:
                    payload["lease_generation"] = mission.lease_generation
                session_id = str(delivery.get("session_id") or video.get("session_id") or "")
                if session_id:
                    payload["session_id"] = session_id
                self._fail_delivery(payload)
        else:
            return

    def _report_completed_media(self, mission: _MissionState) -> bool:
        """将已经冻结的交付结果排入08或0D，失败时等上位机重连再发送。"""
        if mission.completion_payload is None:
            return False
        if (mission.capture_failed or mission.failed_photos) and not mission.delivery_failed:
            mission.delivery_failed = True
            mission.completion_payload = {"reason": "巡检照片未交付"}
        if mission.delivery_failed:
            return self._send_mission(mission, "0D", mission.completion_payload)
        sent = self._send_mission(mission, "08", mission.completion_payload)
        if sent:
            label = "仿真样例视频" if mission.simulation_session else "巡检"
            self._events.info(
                "upstream", f"{label}08已排队 (ticket={mission.ticket})：{mission.completion_payload['videoPath']}"
            )
        return sent

    def _send_mission(
        self, mission: _MissionState, status: str, data: Mapping[str, Any] | None = None
    ) -> bool:
        """延迟媒体使用任务开始时的生产环境编号，避免切机后归属改变。"""
        return self._send(status, data, command_id=mission.command_id, origin=mission.origin)

    def _send_telemetry(
        self, snapshot: VehicleSnapshot, connection_mode: str
    ) -> bool:
        """仿真发送百分比、实机发送电压，并返回空中低电量需求。"""
        low_power: bool | None = None
        if snapshot.battery_valid:
            if connection_mode == "simulation":
                power = snapshot.battery_percentage * 100.0
                if math.isfinite(power):
                    power = max(0.0, min(100.0, power))
                    self._send("0A", {"uavPower": round(power, 2)})
                    low_power = False
            else:
                voltage = snapshot.battery_voltage
                if math.isfinite(voltage) and voltage > 0.0:
                    self._send("0A", {"uavPower": round(voltage, 2)})
                    low_power = voltage < HARDWARE_LOW_VOLTAGE
        x, y, z, _ = snapshot.task_pose
        if snapshot.local_position_valid and snapshot.navigation_ready and all(
            math.isfinite(value) for value in (x, y, z)
        ):
            self._send(
                "0B",
                {
                    "X": round(x, 3),
                    "Y": round(y, 3),
                    "Z": round(z, 3),
                },
            )
        if low_power is True and not self._low_power_reported and self._send("0C"):
            self._low_power_reported = True
            self._events.warn("upstream", "已上报低电量 0C")
        elif low_power is False:
            self._low_power_reported = False
        # 投影器只计算低电量候选；服务层仅在 WebSocket 在线时开放动作触发。
        # 低电量持续时每个遥测周期重申，直到组合被接受或飞行器降落。
        return low_power is True and snapshot.armed

    def _send(
        self, status: str, data: Mapping[str, Any] | None = None, *,
        command_id: str = "", origin: CommandOrigin | None = None,
    ) -> bool:
        """任务状态沿用收件来源；没有任务身份的遥测才读取当前连接。"""
        try:
            target = origin or CommandOrigin("", self._client_no(), self._flight_type)
            payload = make_status(target.client_no, status, data, command_id=command_id, flight_type=target.flight_type)
            if target.url and self._emit_to is not None:
                return self._emit_to(payload, target)
            return self._emit(payload)
        except Exception as exc:  # noqa: BLE001 - 状态插件故障不得影响 GUI 刷新。
            self._events.warn("upstream", f"上位机状态 {status} 排队失败：{exc}")
            return False
