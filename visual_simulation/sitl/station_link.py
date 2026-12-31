"""One ground_station owner in a private SITL namespace, with a fixed JSON command vocabulary.

Only the process owning the socket inherited at launch can submit commands.
The workbench receives snapshots through files and never inherits this socket.
"""

import csv
import io
import math
import select
import socket
import time
from collections import deque
from dataclasses import asdict
from pathlib import Path

from ground_station_core.command_results import reconcile_gap
from ground_station_core.models import MotionGuardMode, motion_guard_error
from ground_station_core.models import (
    WaypointFlightStrategy as Strategy,
)
from ground_station_core.models import (
    WaypointReferenceGenerator as Generator,
)
from ground_station_core.models import (
    WaypointTrackingController as Tracker,
)
from ground_station_core.vehicle_telemetry import VehicleTelemetry
from ground_station_core.waypoint_io import Waypoint
from ground_station_core.waypoint_submission import (
    path_follow_error,
    validate_calibration,
    validate_tag_search,
    validate_waypoint_task,
)

from ..experiment import calibration_mode
from . import station_packets
from .isolation import verify_sockets

# These operations are acknowledged locally, without a ROS flight ticket.
SCENE_COMMANDS = ("inject", "obstacle")


class CaptureRoute:
    """A frozen waypoint-to-photo mapping retained independently of the flight result cursor."""

    def __init__(self, points, photos, indexes):
        if photos and len(photos) != len(points):
            raise ValueError("photoNo 数量必须与航点数量一致")
        if indexes and (len(indexes) != len(points) or any(type(i) is not int or i < 0 for i in indexes)):
            raise ValueError("业务点号必须与执行航点逐点对应")
        # VideoCapture.KIND_UPSTREAM_WAYPOINT / KIND_GCS_WAYPOINT follow command_codec.has_photo_no.
        # An explicit empty photo number still belongs to an upstream command.
        self.kind = 2 if photos else 1
        self.remaining = {}
        for index, values in enumerate(points, 1):
            if Waypoint(*values).is_inspection:
                point_no = indexes[index - 1] if indexes else index
                if not point_no:
                    raise ValueError("巡检点缺少原始业务点号")
                self.remaining[index] = (photos[index - 1] if photos else "", point_no)
        self.mission_sequence = 0
        self.seen = set()

    def claim(self, event, source_id, grant):
        """Consume one matching row. A revisit, duplicate trigger or unrelated owner cannot claim it."""
        index = event["waypoint_index"]
        if (any(type(event[key]) is not int or event[key] <= 0 for key in (
                "mission_sequence", "sequence", "lease_generation", "kind", "waypoint_index"))
                or event["mission_sequence"] != self.mission_sequence
                or event["lease_generation"] != grant or event["source_id"] != source_id
                or event["kind"] != self.kind or event["sequence"] in self.seen
                or index not in self.remaining or event["photo_no"] != self.remaining[index][0]):
            return None
        self.seen.add(event["sequence"])
        return self.remaining.pop(index)[1]


def strategies(options):
    """Bind the available flight strategies to one explicitly provisioned sensor stack."""
    if options["inspection"] or options["baseline_hold_s"]:
        raise ValueError("ground_station 不能与自动巡检或分段实验同时控制")
    mode = calibration_mode(options)
    if options["native_planner"]:
        if mode != "off" or options["tag_search"]:
            raise ValueError("ground_station 原生规划会话不支持校准或自动寻码")
        # A straight run on identical geometry is an explicit operator selection.
        allowed = {
            "hover_on_obstacle": Strategy.HOVER_ON_OBSTACLE,
            "avoid": Strategy.AVOID,
            "straight": Strategy.STRAIGHT,
        }
    else:
        if mode == "single":
            raise ValueError("ground_station 视觉校准需要 multi 服务，校准与否按航点指定")
        allowed = {"straight": Strategy.STRAIGHT}
        if options["video"]["backend"] != "none":
            allowed["line"] = Strategy.LINE_FOLLOW
    if options["strategy"] not in allowed:
        raise ValueError("ground_station 巡线需要真实视觉适配器，避障和遇障悬停需要原生规划")
    return allowed


def _guard(profile):
    """Treat pre-3.12 three-field profiles as monitor-only."""
    return profile[3] if len(profile) == 4 else MotionGuardMode.MONITOR


def check_profile(profile, allowed, snapshot, *, armed=False):
    """Validate before UI submission and again in the isolated worker."""
    if len(profile) not in (3, 4) or any(isinstance(value, bool) or not isinstance(value, int) for value in profile):
        raise ValueError("需要合法的策略、生成器、跟踪器与运动保护")
    strategy, generator, tracker = (kind(value) for kind, value in zip((Strategy, Generator, Tracker), profile))
    if strategy not in allowed.values() or generator == Generator.PLANNER_TRAJECTORY:
        raise ValueError("当前仿真会话不支持该策略或生成器")
    if error := path_follow_error(snapshot, strategy, generator, tracker):
        raise ValueError(error)
    if error := motion_guard_error(strategy, _guard(profile), snapshot):
        raise ValueError(error)
    if strategy.requires_avoidance and (
        tracker != Tracker.TRAJECTORY_PD_DOB or generator == Generator.STEP_POSITION
        or (strategy == Strategy.AVOID and generator != Generator.TRAPEZOIDAL_PROFILE)
    ):
        raise ValueError("避障须使用连续参考和轨迹跟踪，自主避障仅接受梯形偏航参考")
    if snapshot.navigation_frame != "odom":
        raise ValueError("ground_station 隔离会话只支持 odom 绝对坐标")
    if error := snapshot.strategy_error(strategy):
        raise ValueError(error)
    if armed and (not snapshot.waypoint_configuration_locked or tuple(profile[:3]) != (
        snapshot.flight_strategy, snapshot.locked_reference_generator, snapshot.locked_tracking_controller,
    )):
        raise ValueError("飞行配置与机载锁定策略、生成器或跟踪器不符")
    return strategy


def _ready(mission, profile, snapshot, *, armed=False, search=False):
    """Do not accept a demo CHECK_LINE reply, a missing camera, or stale search capability."""
    manifest = mission.rec.manifest
    strategy = check_profile(profile, strategies(mission.options), snapshot, armed=armed)
    timed = calibration_mode(mission.options) == "timed"
    if manifest.get("preflight", {}).get("simulation_calibration", False) != timed:
        raise ValueError("机载定时校准读回与本轮选择不符")
    if strategy.requires_avoidance:
        lidar = getattr(mission.node, "lidar", None)
        if not manifest.get("planner") or "planner" not in mission.stack.processes or not getattr(lidar, "fresh", False):
            raise ValueError("未确认原生规划器和本轮真实扫描输入")
    if strategy == Strategy.LINE_FOLLOW and not manifest.get("line_sources"):
        raise ValueError("仿真巡线视觉未就绪")
    if search:
        if not mission.options["tag_search"] or getattr(mission.node.tag, "tag_search_protocol", 0) != 1:
            raise ValueError("本轮未启用自动寻码或校准服务未就绪")
        if error := snapshot.tag_search_error():
            raise ValueError(error)


def _same_tag_table(expected, actual):
    """The service converts yaw between degrees and radians on save and readback."""
    if expected.keys() != actual.keys():
        return False
    for tag_id, tag in expected.items():
        saved = actual[tag_id]
        if ((tag.x, tag.y, tag.z, tag.size_m) != (saved.x, saved.y, saved.z, saved.size_m)
                or not math.isclose(tag.yaw_rad, saved.yaw_rad, rel_tol=1e-14, abs_tol=1e-14)):
            return False
    return True


def _configure(mission, points, tags, number):
    """Use the simulation service's own save and readback transaction before dispatch."""
    node = mission.node
    required = {p.calibration_tag_id for p in points if p.is_calibration}
    mode = calibration_mode(mission.options)
    validate_calibration(points, mode, False)
    if mode == "timed":
        if tags:
            raise ValueError("定时校准不写入 Tag 表")
        return
    if not required:
        if tags:
            raise ValueError("无校准任务不能修改 Tag 表")
        return
    status = node.tag
    if (not status or not status.service_available or status.active or status.automatic_owner
            or status.application_state == status.APPLICATION_UNKNOWN
            or node.count_services("/correction_service/start") != 1):
        raise ValueError("仿真校准服务未就绪或正忙")
    if not tags:
        if not required.issubset(status.configured_tag_ids):
            raise ValueError("仿真标记缓存缺少本次所需 ID")
        mission.rec.event("tag_cache", "采用本会话校准缓存", ids=list(status.configured_tag_ids))
        return
    if required != set(map(int, tags)):
        raise ValueError("航线必须完整指定本次所需 Tag")
    from correction_service.config import parse_tag_csv

    from correction_interfaces.srv import ConfigureTags

    data = io.StringIO()
    writer = csv.writer(data)
    writer.writerow(("tag_id", "x", "y", "z", "yaw_deg", "size_m"))
    for tag_id, values in tags.items():
        writer.writerow([int(tag_id), *values])
    expected = parse_tag_csv(data.getvalue())
    service = "/correction_service/configure_tags"
    if node.count_services(service) != 1:
        raise ValueError("没有唯一仿真 Tag 配置服务")
    client = node.create_client(ConfigureTags, service)
    try:
        mission.wait(client.service_is_ready, 6, "Tag 服务")
        request = ConfigureTags.Request(
            save=True,
            source_id=mission.ctrl.source_id,
            sequence=number,
            csv=data.getvalue(),
            expected_service_instance_id=status.service_instance_id,
            expected_window_revision=status.window_revision,
        )
        # Saving changes the session cache. Do not start it after a takeover or lease change.
        mission.poll_control()
        future = client.call_async(request)
        mission.wait(future.done, 6, "Tag 保存")
        result = future.result()
        if (
            not result.accepted
            or result.service_instance_id != status.service_instance_id
            or Path(result.config_path) != mission.rec.path / "config/correction/tag_pose.csv"
            or not _same_tag_table(expected, parse_tag_csv(result.csv))
        ):
            raise ValueError(f"仿真 Tag 保存回读不一致 {result.message}")
        mission.wait(
            lambda: (
                node.tag.service_instance_id == result.service_instance_id
                and node.tag.window_revision == result.window_revision
                and set(node.tag.configured_tag_ids) == required
            ),
            6,
            "Tag 缓存生效",
        )
        mission.rec.event("tag_cache", "已核对航线标记表", csv=result.csv, revision=result.window_revision)
    finally:
        node.destroy_client(client)


def route_rows(points):
    """Save execution coordinates in scene units, preserving both independent flags."""
    return [
        {
            "index": i,
            "x": p.x,
            "y": p.y,
            "z": p.z,
            "yaw_deg": math.degrees(p.yaw),
            "inspection": p.is_inspection,
            "continue_window": p.continue_window,
            "tag_id": p.calibration_tag_id if p.is_calibration else None,
        }
        for i, p in enumerate(points, 1)
    ]


def _grant(command):
    return tuple(command.get(key) for key in ("client_instance", "connection_generation", "lease_generation"))


def _authorized(ctrl, command):
    """A reconnection or a new grant invalidates even an otherwise identical command."""
    snapshot, instance, generation, grant = ctrl.command_context()
    identity = _grant(command)
    if (any(type(value) is not int or value <= 0 for value in identity)
            or identity != (instance, generation, grant)
            or not snapshot.control_authority or snapshot.endpoint_conflict
            or snapshot.lease_owner != ctrl.source_id or snapshot.lease_client_instance != instance
            or snapshot.lease_generation != grant):
        raise ValueError("隔离连接或持权代次已改变，旧命令已取消")
    if command["op"] in ("takeoff", "waypoints") and command.get("navigation") != [
        snapshot.navigation_frame, snapshot.navigation_map,
    ]:
        raise ValueError("导航坐标系或地图已改变，请重新确认")
    return snapshot


def _check_layout_path(rec, snapshot, rows, *, search=False):
    """Check actual ground_station edits against the frozen room, using the controller's odom pose."""
    scene = rec.manifest["scene"]
    if "layout_hash" not in scene:
        return
    from ..inspection_plan import check_path

    x, y, z, yaw = snapshot.task_pose
    start = {"x": x, "y": y, "z": z, "yaw_deg": math.degrees(yaw)}
    checked = check_path(scene, rows, start=start, search=search)
    evidence = {"start": start, "layout_hash": scene["layout_hash"], "search": search, "result": checked}
    rec.event("path_preflight", "已核对手动航段与布局净空", **evidence)
    return evidence


def _dispatch(mission, command, channel):
    """Keep motion requests on the production ground_station controller. Never dispatch arbitrary RPC."""
    ctrl, node, rec = mission.ctrl, mission.node, mission.rec
    if select.select([channel], [], [], 0)[0]:
        mission.poll_control()
    op = command["op"]
    before = _authorized(ctrl, command)
    if op == "obstacle":
        lidar = getattr(node, "lidar", None)
        if not mission.options["native_planner"] or lidar is None:
            raise ValueError("当前仿真未启用原生扫描")
        revision = lidar.set_obstacle(command.get("enabled"), center_xy=command.get("center_xy"))
        rec.event("obstacle_request", "圆柱设置已排队，等待有效扫描", revision=revision,
                  enabled=command["enabled"], center_xy=command.get("center_xy"), number=command["number"])
        return None
    if op == "inject":
        if (command["action"] in ("hide_tags", "camera_stop")
                and mission.options["video"]["backend"] == "none"):
            raise ValueError("无图仿真未启用相机，不支持视觉扰动")
        if node.feed.ue and command["action"] == "hide_tags":
            raise ValueError("UE 当前不支持飞行中隐藏 Tag，未施加扰动")
        node.feed.schedule.inject(command["action"], command["duration_s"])
        return None
    confirmed = {
        "confirmed_generation": command["connection_generation"],
        "confirmed_lease_generation": command["lease_generation"],
    }
    if op in ("takeoff", "waypoints"):
        confirmed["confirmed_navigation"] = tuple(command["navigation"])
        confirmed["motion_guard"] = _guard(command["profile"])
    if op == "takeoff":
        if before.flight_active:
            raise ValueError("已在执行飞行，拒绝重复起飞")
        mission._gate()
        snapshot = _authorized(ctrl, command)
        if snapshot.flight_active:
            raise ValueError("自检期间已开始飞行，拒绝重复起飞")
        _ready(mission, command["profile"], snapshot)
        x, y, _, yaw = snapshot.task_pose
        _check_layout_path(rec, snapshot, [{"x": x, "y": y, "z": command["height"], "yaw_deg": math.degrees(yaw)}])
        mission.poll_control()
        ticket = ctrl.request_takeoff(command["height"], *command["profile"][:3], **confirmed)
        # The last IDLE sample can predate an accepted takeoff still in flight to the FCU.
        mission.flight_requested = True
        return ticket
    if op == "land":
        return ctrl.request_land(**confirmed)
    if op == "hover":
        return ctrl.request_hover(**confirmed)
    if op == "motion":
        return ctrl.adjust_velocity(*command["velocity"], **confirmed)
    if op == "stick":
        return ctrl.send_stick(
            command["axes"], start=command["start"], sampled_at=command["sampled_at"], **confirmed,
        )
    if op == "clear_abnormal":
        return ctrl.request_clear_abnormal(**confirmed)
    if op != "waypoints":
        raise ValueError("隔离区不支持该操作")
    if not before.armed or not before.control_authority or before.navigation_frame != "odom":
        raise ValueError("须先起飞并持有控制权，使用 odom 航点")
    profile = command["profile"]
    _ready(mission, profile, before, armed=True, search=command["search"])
    points = validate_waypoint_task(
        (Waypoint(*p) for p in command["points"]), coordinate_frame="odom", strategy=profile[0],
        local_coordinates=command.get("local_coordinates", False),
    )
    if mission.options["native_planner"] and any(p.is_calibration for p in points):
        raise ValueError("ground_station 原生规划会话不能提交校准航点")
    search = validate_tag_search(before, points, command["search"])
    verify_sockets(mission.stack.processes, ctrl, node)
    mission.poll_control()
    rows = route_rows(points)
    # Reject an invalid edit before changing the session-local cache. A save
    # and readback can take seconds, so its starting pose may no longer apply.
    checked = _check_layout_path(rec, before, rows, search=search) if command["tags"] else None
    _configure(mission, points, command["tags"], command["number"])
    after = _authorized(ctrl, command)
    if (
        not after.armed
        or not after.control_authority
        or after.endpoint_conflict
        or before.active_command_identity != after.active_command_identity
    ):
        raise ValueError("核对标记时任务或租约发生变化")
    _ready(mission, profile, after, armed=True, search=search)
    if not checked or before.task_pose != after.task_pose:
        checked = _check_layout_path(rec, after, rows, search=search)
    mission.poll_control()
    ticket = ctrl.request_waypoints(
        points, *profile[:3], command["photo_nos"], tag_search=search,
        local_coordinates=command.get("local_coordinates", False), **confirmed,
    )
    node.points = rows
    node.waypoint, node.last_leg = -1, None
    execution = {"ticket": ticket, "request": command, "points": rows}
    if checked:
        execution["path_preflight"] = checked
    rec.event("submitted", "ground_station 提交执行副本", **execution)
    rec.update(executions=[*rec.manifest.get("executions", []), execution])
    return ticket


def _display_snapshot(snapshot, tickets):
    """Map only the UI copy. Never let a different owner or lease reuse this request."""
    data = asdict(snapshot)
    data["active_command_sequence"] = tickets.get(snapshot.active_command_identity, 0)
    return data


class _Stop(Exception):
    """The host is cancelling and still owns the response half of the socket."""


_TAKEOVER = {
    "motion": ("takeoff", "waypoints", "stick"),
    "stick": ("takeoff", "waypoints", "motion"),
    "hover": ("takeoff", "waypoints", "motion", "stick"),
    "land": ("takeoff", "waypoints", "motion", "stick"),
}


def _preempted(request):
    """A stick continuation or release belongs to an older gesture and cannot preempt a new route."""
    if request["op"] == "stick" and not request["start"]:
        return ()
    return _TAKEOVER.get(request["op"], ())


class _Link:
    """The mission thread services this same queue during both idle time and ROS waits."""

    def __init__(self, mission, channel, session):
        self.mission, self.channel, self.session = mission, channel, session
        self.ctrl, self.rec = mission.ctrl, mission.rec
        self.last = self.cursor = 0
        self.started = False
        self.cancelled_dispatch = False
        self.active = None
        self.queue = deque()
        self.tickets = {}  # Raw controller ticket to the frozen station request.
        self.confirmed = None  # A final receipt may precede its active command in ControlStatus.
        self._manual_pending = False
        self._calibration = self._last_tag = None
        self.capture_routes = {}  # An arrival can outlive the final waypoints result.
        self.captures = deque()
        mission.node.station_capture = self.captures.append
        self.outcomes = []
        self.replies = deque()
        self.next_frame = self.last_pose = 0.0
        self.stamp_ns = 0
        self.hangup = select.poll()
        self.hangup.register(channel, select.POLLRDHUP)
        # The ROS thread checks EOF / half-close independently of the mission thread's read loop.
        delivery = select.poll()
        delivery.register(channel, select.POLLRDHUP)
        self.guard = self.ctrl.guard_dispatch(lambda: bool(delivery.poll(0)))

    def _drain(self):
        """Read through queued requests before dispatch. A STOP takes priority over all of them."""
        while True:
            try:
                request = station_packets.receive(self.channel, socket.MSG_DONTWAIT)
            except BlockingIOError:
                return
            if request is None or request.get("op") == "stop":
                closed = self.hangup.poll(0)
                if closed and closed[0][1] & select.POLLHUP:
                    raise ConnectionError("ground_station 已断开，停止投递控制命令")
                if request is None:
                    # A saturated host socket can only signal cancellation with SHUT_WR.
                    raise _Stop
            number = request.get("number")
            if request.get("session") != self.session or type(number) is not int or number <= self.last:
                raise ValueError("会话 ID 或命令序号无效")
            self.last = number
            if request["op"] == "stop":
                raise _Stop
            if not self.started:
                self._reject(request, "隔离会话尚未就绪")
                continue
            if _preempted(request):
                try:
                    _authorized(self.ctrl, request)
                except ValueError as exc:
                    self._reject(request, str(exc))
                    continue
                self._preempt(request["op"])
            self.queue.append(request)

    def _preempt(self, op):
        """Only an authorized takeover can discard an older preflight or unsent movement."""
        names = _TAKEOVER[op]
        self.guard.revoke(names)
        retained = deque()
        for queued in self.queue:
            if queued["op"] in names:
                self._reject(queued, "已收到接管指令，旧命令未发送")
            else:
                retained.append(queued)
        self.queue = retained

    def _reply(self, result):
        """One atomic packet per reliable event. A full socket delays only the writer."""
        frame = {"session": self.session, "result": result}
        try:
            packet = station_packets.encode(self.channel, frame)
        except ValueError:
            # The complete text remains in the timeline, even with a very small SO_SNDBUF.
            frame["result"] = dict(result, message="回执全文见本轮 timeline.jsonl")
            packet = station_packets.encode(self.channel, frame)
        self.replies.append(packet)

    def _reject(self, request, reason):
        """A local rejection is terminal only for requests never submitted to the controller."""
        result = {"ticket": request["number"], "command": request["op"], "success": False,
                  "message": reason, "final": True}
        self.rec.event("rejected", reason, request=request)
        self._reply(result)
        if request["op"] not in (*SCENE_COMMANDS, "motion", "stick", "hover"):
            self.outcomes.append(dict(result, ticket=None, number=request["number"]))

    def _bind_capture(self, ticket, request, route):
        """Publish the authoritative ticket mapping before any queued ROS arrival can be drained."""
        route.mission_sequence = ticket
        self.capture_routes[ticket] = route, request
        binding = {"ticket": request["number"], "mission_sequence": ticket, "source_id": self.ctrl.source_id,
                   "lease_generation": request["lease_generation"]}
        self.replies.append(station_packets.encode(self.channel, {"session": self.session, "capture_task": binding}))

    def _captures(self):
        """Record the source timestamp, not the time of a later camera or UI callback."""
        while self.captures:
            stamp_ns, arrival_ns, observed = self.captures.popleft()
            raw = observed["mission_sequence"]
            route, request = self.capture_routes.get(raw, (None, None))
            point_no = route and route.claim(observed, self.ctrl.source_id, request["lease_generation"])
            if not point_no:
                self.rec.event("ignored_capture", "抓拍与本轮巡检不匹配或重复", stamp_ns=stamp_ns, **observed)
                continue
            event = dict(observed, session_id=self.session, ticket=request["number"])
            self.rec.event(
                "gimbal_capture", "机载到点抓拍", t=self.rec.seconds(stamp_ns), stamp_ns=stamp_ns,
                arrival_ns=arrival_ns, point_no=point_no, command_id=request["command_id"],
                staged_command_id=request["staged_command_id"], profile_version=request["profile_version"], **event,
            )
            frame = {"session": self.session, "capture": event, "point_no": point_no}
            self.replies.append(station_packets.encode(self.channel, frame))
            if not route.remaining:
                del self.capture_routes[raw]

    def _receipts(self):
        """Recover missing final results by controller ticket, then translate only UI copies."""
        self._captures()
        gap, results = reconcile_gap(
            self.cursor, self.ctrl.results_after(self.cursor), tuple(self.tickets), self.ctrl.wait_for_result,
        )
        if gap:
            self.rec.event("receipt_gap", "控制器回执增量缺失，按在途票补查", first=gap.start, last=gap.stop - 1)
        for result in results:
            self.cursor = result.sequence
            request = self.tickets.get(result.ticket)
            if request is None or result.command != request["op"]:
                continue
            # Local transport failures and motion send notices have no onboard identity.
            remote = result.source_id or result.lease_generation or (result.success and result.final)
            if remote and (result.source_id != self.ctrl.source_id
                           or result.lease_generation != request["lease_generation"]):
                self.rec.event("stale_receipt", "忽略来源或持权代次不匹配的回执", result=asdict(result))
                continue
            raw = asdict(result)
            self.rec.event("receipt", result.message, result=raw, number=request["number"])
            self._reply(dict(raw, ticket=request["number"]))
            if result.final:
                del self.tickets[result.ticket]
                if (result.success and result.command != "clear_abnormal"
                        and (self.confirmed is None or request["number"] > self.confirmed[1]["number"])):
                    self.confirmed = result.ticket, request
                    self._manual_pending = result.command in ("motion", "stick", "hover")
                # STOP may reach the ROS sender before this loop reads the socket.
                if not remote and (self.guard.stopped or self.hangup.poll(0)):
                    self.cancelled_dispatch = True
                if not result.success:
                    self.capture_routes.pop(result.ticket, None)
                if result.command not in ("motion", "stick", "hover"):
                    self.outcomes.append(dict(raw, number=request["number"]))
                if result.success and result.command == "land":
                    self.mission.sorties += 1

    def _sync_takeover(self, request):
        """Start waypoint preflight on the acknowledged manual command, never on its predecessor."""
        if not self._manual_pending:
            return
        ticket, previous = self.confirmed
        if _grant(previous) != _grant(request):
            return
        expected = self.ctrl.source_id, previous["lease_generation"], ticket
        # Mission.wait continues pumping STOP, takeovers and grant checks between status frames.
        self.mission.wait(
            lambda: _authorized(self.ctrl, request).active_command_identity == expected,
            station_packets.STATUS_TIMEOUT_S, "等待机载状态确认手动接管",
        )
        self._manual_pending = False

    def _flush(self):
        """Preserve FIFO ordering even when the display consumer stalls."""
        while self.replies:
            try:
                self.channel.send(self.replies[0], socket.MSG_DONTWAIT)
            except BlockingIOError:
                return
            self.replies.popleft()

    def _display_calibration(self, display):
        """Use the observer's CorrectionStatus without adding a second subscription to the controller."""
        from correction_service import INTERFACE_VERSION

        if self._calibration is None:
            self._calibration = VehicleTelemetry(self.ctrl.source_id)
        node = self.mission.node
        status = node.tag
        # Only a new ROS message refreshes the service timeout, never a display tick.
        if status is not self._last_tag:
            self._last_tag = status
            if status is None:
                self._calibration.update_calibration(None)
            else:
                try:
                    self._calibration.observe_calibration(
                        status, INTERFACE_VERSION, lambda: node.count_publishers("/correction_service/status"),
                    )
                except AttributeError:
                    self._calibration.update_calibration(None, "仿真校准服务状态缺少必要字段")
        reading = self._calibration.snapshot()
        display["calibration_config"] = asdict(reading.calibration_config) if reading.calibration_config else None
        display["calibration_service_error"] = reading.calibration_service_error
        display["calibration_service_warning"] = reading.calibration_service_warning

    def _display(self):
        """Snapshots are replaceable. Results have their own reliable queue."""
        snapshot, instance, generation, grant = self.ctrl.command_context()
        tickets = {
            (self.ctrl.source_id, request["lease_generation"], ticket): request["number"]
            for ticket, request in self.tickets.items()
            if _grant(request) == (instance, generation, grant)
        }
        if self.confirmed:
            ticket, request = self.confirmed
            if _grant(request) == (instance, generation, grant):
                tickets[self.ctrl.source_id, grant, ticket] = request["number"]
        if samples := self.ctrl.preview_samples(self.last_pose):
            self.last_pose, self.stamp_ns, _ = samples[-1]
        feed = self.mission.node.feed
        display = _display_snapshot(snapshot, tickets)
        if calibration_mode(self.mission.options) == "multi":
            self._display_calibration(display)
        if self._manual_pending and display["active_command_sequence"] == self.confirmed[1]["number"]:
            self._manual_pending = False
        # A reconnect may invalidate a grant just as the snapshot is being sampled.
        if not grant:
            display["control_authority"] = False
        frame = {
            "session": self.session, "snapshot": display,
            "client_instance": instance, "connection_generation": generation, "lease_generation": grant,
            "stamp_ns": self.stamp_ns, "capture_status": feed.rig.latest_status if feed.rig else None,
            "truth": feed.last, "time": self.rec.seconds(),
        }
        if self.mission.options["native_planner"]:
            # Only references to completed files belong in the control socket.
            frame["scan"] = self.mission.node.lidar.preview
        packet = station_packets.encode(self.channel, frame, display=True)
        try:
            self.channel.send(packet, socket.MSG_DONTWAIT)
        except BlockingIOError:
            pass

    def poll(self):
        """Pump cancellation, receipts and display snapshots inside Mission.wait as well."""
        self._drain()
        if self.started and time.monotonic() >= self.next_frame:
            self.next_frame = time.monotonic() + 0.05  # Display only, independent of the control lease.
            self._receipts()
            self._flush()
            self._display()
            self._drain()
        if self.active:
            _authorized(self.ctrl, self.active)
            if any(self.active["op"] in _preempted(request) for request in self.queue):
                raise ValueError("投递前收到接管指令，旧命令未发送")

    def run(self):
        """Dispatch fixed operations on the production client, never a generic RPC."""
        mission = self.mission
        mission.start()
        self.started = True
        self.rec.event("ready", "ground_station 就绪，等待人工操作", station_id=self.session,
                       strategies=list(strategies(mission.options)))
        while True:
            mission.stack.check()
            if error := mission.node.feed.error or mission.telemetry.error or self.rec.timeline_error:
                raise RuntimeError(str(error))
            self.poll()
            if not self.queue:
                select.select([self.channel], [], [], 0.01)
                continue
            self.active = request = self.queue.popleft()
            try:
                route = None
                if request["op"] == "waypoints":
                    route = CaptureRoute(request["points"], request["photo_nos"], request["point_indexes"])
                    self._sync_takeover(request)
                ticket = _dispatch(mission, request, self.channel)
            except (ValueError, RuntimeError, TimeoutError) as exc:
                self._reject(request, str(exc))
            else:
                if ticket is not None:
                    self.tickets[ticket] = request
                    if route and route.remaining:
                        self._bind_capture(ticket, request, route)
                elif request["op"] in SCENE_COMMANDS:
                    detail = "圆柱设置已排队，等待有效扫描" if request["op"] == "obstacle" else "已排入仿真扰动"
                    self._reply({"ticket": request["number"], "command": request["op"], "success": True,
                                 "final": True, "message": detail})
                mapping = {}
                if request["op"] == "waypoints":
                    mapping = {key: request[key] for key in (
                        "point_indexes", "photo_nos", "command_id", "staged_command_id", "profile_version",
                    )}
                self.rec.event("request", request["op"], ticket=ticket, number=request["number"],
                               profile=request.get("profile"), source_id=self.ctrl.source_id,
                               lease_generation=request["lease_generation"], **mapping)
            self.active = None

    def stop(self):
        """Settle delivered results. Missing onboard evidence remains unknown on cancellation."""
        self.guard.revoke()
        self.rec.event("stop", "ground_station 主动停止仿真")
        if self.active:
            self.queue.appendleft(self.active)
        for request in self.queue:
            self._reject(request, "主动停止仿真，命令未发送")
        if self.started:
            self._receipts()
        interrupted = (not self.started or bool(self.queue) or bool(self.tickets)
                       or self.cancelled_dispatch or not self.mission._landed())
        if self.started and (self.tickets or self.capture_routes):
            # Protective LAND can produce the final result of a previously accepted takeoff.
            self._flush()
            self.mission.settle_flight()
            self._receipts()
        for ticket, request in self.tickets.items():
            self.rec.event("unresolved", "停止时缺少可靠终态，结果未知", ticket=ticket, number=request["number"])
        while self.replies:
            self._flush()
            # The parent keeps reading after SHUT_WR. A dead reader must not block cleanup forever.
            if self.replies and not select.select([], [self.channel], [], 2.5)[1]:
                self.rec.event("unresolved", "回执通道已阻塞，未送达终态见时间线", count=len(self.replies))
                return "cancelled", "停止时回执未全部送达"
        if interrupted:
            return "cancelled", "ground_station 在初始化、飞行或命令执行中结束会话"
        return "complete", None


def serve(mission, channel, session):
    """Distinguish an explicit half-close from an unexpected loss of the station owner."""
    if not session:
        raise ValueError("缺少 ground_station 会话标识")
    strategies(mission.options)
    link = _Link(mission, channel, session)
    previous, mission.poll_control = mission.poll_control, link.poll
    try:
        link.run()
    except _Stop:
        return link.stop()
    finally:
        link.guard.revoke()
        mission.node.station_capture = None
        mission.poll_control = previous
        if link.outcomes:
            mission.rec.update(task_results=link.outcomes)
