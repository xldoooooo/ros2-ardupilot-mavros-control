"""One ground_station owner in a private SITL namespace, with a fixed JSON command vocabulary.

Only the process owning the socket inherited at launch can submit commands.
The workbench receives snapshots through files and never inherits this socket.
"""

import csv
import io
import json
import math
import select
import socket
import time
from dataclasses import asdict
from pathlib import Path

from ground_station_core.models import (
    WaypointFlightStrategy as Strategy,
)
from ground_station_core.models import (
    WaypointReferenceGenerator as Generator,
)
from ground_station_core.models import (
    WaypointTrackingController as Tracker,
)

from . import STATION_DRIVER
from .isolation import verify_sockets


def strategies(options):
    """Bind the available flight strategies to one explicitly provisioned sensor stack."""
    if options["inspection"] or options["baseline_hold_s"]:
        raise ValueError("ground_station 不能与自动巡检或分段实验同时控制")
    if options["native_planner"]:
        if options["correction"] != "off" or options["tag_search"]:
            raise ValueError("ground_station 原生规划会话不支持校准或自动寻码")
        # A straight run on identical geometry is an explicit operator selection.
        allowed = {
            "hover_on_obstacle": Strategy.HOVER_ON_OBSTACLE,
            "avoid": Strategy.AVOID,
            "straight": Strategy.STRAIGHT,
        }
    else:
        if options["correction"] != "multi":
            raise ValueError("ground_station 视觉会话需要 multi 服务，校准与否按航点指定")
        allowed = {"straight": Strategy.STRAIGHT, "line": Strategy.LINE_FOLLOW}
    if options["strategy"] not in allowed:
        raise ValueError("ground_station 巡线需要真实视觉适配器，避障和遇障悬停需要原生规划")
    return allowed


def check_profile(profile, allowed, snapshot, *, armed=False):
    """Validate before UI submission and again in the isolated worker."""
    if len(profile) != 3 or any(isinstance(value, bool) or not isinstance(value, int) for value in profile):
        raise ValueError("需要合法的策略、生成器与跟踪器")
    strategy, generator, tracker = (kind(value) for kind, value in zip((Strategy, Generator, Tracker), profile))
    if strategy not in allowed.values() or generator == Generator.PLANNER_TRAJECTORY:
        raise ValueError("当前仿真会话不支持该策略或生成器")
    if strategy.requires_avoidance and (
        tracker != Tracker.TRAJECTORY_PD_DOB or generator == Generator.STEP_POSITION
        or (strategy == Strategy.AVOID and generator != Generator.TRAPEZOIDAL_PROFILE)
    ):
        raise ValueError("避障须使用连续参考和轨迹跟踪，自主避障仅接受梯形偏航参考")
    if snapshot.navigation_frame != "odom":
        raise ValueError("ground_station 隔离会话只支持 odom 绝对坐标")
    if error := snapshot.strategy_error(strategy):
        raise ValueError(error)
    if armed and (not snapshot.waypoint_configuration_locked or tuple(profile) != (
        snapshot.flight_strategy, snapshot.locked_reference_generator, snapshot.locked_tracking_controller,
    )):
        raise ValueError("飞行配置与机载锁定策略、生成器或跟踪器不符")
    return strategy


def _ready(mission, profile, snapshot, *, armed=False, search=False):
    """Do not accept a demo CHECK_LINE reply, a missing camera, or stale search capability."""
    manifest = mission.rec.manifest
    strategy = check_profile(profile, strategies(mission.options), snapshot, armed=armed)
    if strategy.requires_avoidance:
        lidar = getattr(mission.node, "lidar", None)
        if not manifest.get("planner") or "planner" not in mission.stack.processes or not getattr(lidar, "previous", None):
            raise ValueError("未确认原生规划器和本轮真实扫描输入")
    if strategy == Strategy.LINE_FOLLOW and not manifest.get("line_sources"):
        raise ValueError("仿真巡线视觉未就绪")
    if search:
        if not mission.options["tag_search"] or getattr(mission.node.tag, "tag_search_protocol", 0) != 1:
            raise ValueError("本轮未启用自动寻码或校准服务未就绪")
        if error := snapshot.tag_search_error():
            raise ValueError(error)


def _configure(mission, points, tags, number):
    """Use the simulation service's own save and readback transaction before dispatch."""
    node = mission.node
    required = {p.calibration_tag_id for p in points if p.is_calibration}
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
        future = client.call_async(request)
        mission.wait(future.done, 6, "Tag 保存")
        result = future.result()
        if (
            not result.accepted
            or result.service_instance_id != status.service_instance_id
            or Path(result.config_path) != mission.rec.path / "config/correction/tag_pose.csv"
            or parse_tag_csv(result.csv) != expected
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


def _require_owner(channel):
    """A disconnected ground_station may have left requests buffered during a slow service call."""
    poll = select.poll()
    poll.register(channel, select.POLLRDHUP)
    if poll.poll(0):
        raise ConnectionError("ground_station 已断开，停止投递控制命令")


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
    from ground_station_core.ros_controller import (
        validate_tag_search,
        validate_waypoint_task,
    )
    from ground_station_core.waypoint_io import Waypoint

    ctrl, node, rec = mission.ctrl, mission.node, mission.rec
    _require_owner(channel)
    op = command["op"]
    if op == "inject":
        if node.feed.ue and command["action"] == "hide_tags":
            raise ValueError("UE 当前不支持飞行中隐藏 Tag，未施加扰动")
        node.feed.schedule.inject(command["action"], command["duration_s"])
        return None
    if op == "takeoff":
        if ctrl.snapshot().armed:
            raise ValueError("已在执行飞行，拒绝重复起飞")
        mission._gate()
        snapshot = ctrl.snapshot()
        _ready(mission, command["profile"], snapshot)
        x, y, _, yaw = snapshot.task_pose
        _check_layout_path(rec, snapshot, [{"x": x, "y": y, "z": command["height"], "yaw_deg": math.degrees(yaw)}])
        _require_owner(channel)
        return ctrl.request_takeoff(command["height"], *command["profile"])
    if op == "land":
        return ctrl.request_land()
    if op == "hover":
        return ctrl.request_hover()
    if op == "motion":
        return ctrl.adjust_velocity(*command["velocity"])
    if op != "waypoints":
        raise ValueError("隔离区不支持该操作")
    before = ctrl.snapshot()
    if not before.armed or not before.control_authority or before.navigation_frame != "odom":
        raise ValueError("须先起飞并持有控制权，使用 odom 航点")
    profile = command["profile"]
    _ready(mission, profile, before, armed=True, search=command["search"])
    points = validate_waypoint_task(
        (Waypoint(*p) for p in command["points"]), coordinate_frame="odom", strategy=profile[0],
    )
    if mission.options["native_planner"] and any(p.is_calibration for p in points):
        raise ValueError("ground_station 原生规划会话不能提交校准航点")
    search = validate_tag_search(before, points, command["search"])
    verify_sockets(mission.stack.processes, ctrl, node)
    rows = route_rows(points)
    # Reject an invalid edit before changing the session-local cache. A save
    # and readback can take seconds, so its starting pose may no longer apply.
    checked = _check_layout_path(rec, before, rows, search=search) if command["tags"] else None
    _configure(mission, points, command["tags"], command["number"])
    after = ctrl.snapshot()
    if (
        not after.armed
        or not after.control_authority
        or after.endpoint_conflict
        or before.active_command_sequence != after.active_command_sequence
    ):
        raise ValueError("核对标记时任务或租约发生变化")
    _ready(mission, profile, after, armed=True, search=search)
    if not checked or before.task_pose != after.task_pose:
        checked = _check_layout_path(rec, after, rows, search=search)
    _require_owner(channel)
    ticket = ctrl.request_waypoints(points, *profile, command["photo_nos"], tag_search=search)
    node.points = rows
    node.waypoint, node.last_leg = -1, None
    execution = {"ticket": ticket, "request": command, "points": rows}
    if checked:
        execution["path_preflight"] = checked
    rec.event("submitted", "ground_station 提交执行副本", **execution)
    rec.update(executions=[*rec.manifest.get("executions", []), execution])
    return ticket


def _display_snapshot(snapshot, tickets):
    """Map only the UI copy to the same session ticket space as command receipts."""
    data = asdict(snapshot)
    # Internal calls such as set_rates consume controller tickets. Unknown or
    # completed commands must never match an unrelated local waypoint submission.
    data["active_command_sequence"] = tickets.get(snapshot.active_command_sequence, 0)
    return data


def serve(mission, fd, session):
    """Return complete telemetry snapshots and ordered receipts, until STOP or parent EOF."""
    ctrl, rec, node = mission.ctrl, mission.rec, mission.node
    if not session:
        raise ValueError("缺少 ground_station 会话标识")
    allowed = strategies(mission.options)
    rec.update(station_id=session, driver=STATION_DRIVER, reproduce=None)
    channel = socket.socket(fileno=fd)
    last = sequence = 0
    tickets = {}
    outcomes = []
    pending = []
    next_frame = 0
    try:
        mission.start()
        rec.event("ready", "ground_station 就绪，等待人工操作", station_id=session, strategies=list(allowed))
        while True:
            mission.stack.check()
            if error := node.feed.error or mission.telemetry.error or rec.timeline_error:
                raise RuntimeError(str(error))
            if select.select([channel], [], [], 0.01)[0]:
                packet = channel.recv(262144)
                if not packet:
                    raise ConnectionError("ground_station 已断开")
                request = json.loads(packet)
                if request["session"] != session or request["number"] <= last:
                    raise ValueError("会话 ID 或命令序号无效")
                last = request["number"]
                if request["op"] == "stop":
                    rec.event("stop", "ground_station 主动停止仿真")
                    for result in outcomes:
                        if not result["success"]:
                            return "failed", result["message"]
                    if ctrl.snapshot().armed or tickets:
                        return "cancelled", "ground_station 在飞行或命令执行中结束会话"
                    return "complete", None
                try:
                    ticket = _dispatch(mission, request, channel)
                    if ticket is not None:
                        tickets[ticket] = last
                    rec.event("request", request["op"], ticket=ticket, number=last, profile=request.get("profile"))
                except (ValueError, RuntimeError, TimeoutError) as exc:
                    rec.event("rejected", str(exc), request=request)
                    rejection = {
                        "ticket": last,
                        "command": request["op"],
                        "success": False,
                        "message": str(exc),
                    }
                    pending.append(rejection)
                    if request["op"] != "inject":
                        outcomes.append(rejection)
                        rec.update(task_results=outcomes)
            if time.monotonic() < next_frame:
                continue
            next_frame = time.monotonic() + 0.05  # Display rate only, independent of the control lease.
            for result in ctrl.results_after(sequence):
                sequence = result.sequence
                if result.ticket not in tickets:
                    continue
                if result.final and result.success and result.command == "land":
                    mission.sorties += 1
                pending.append(dict(asdict(result), ticket=tickets[result.ticket]))
                rec.event("receipt", result.message, result=asdict(result))
                if result.final:
                    tickets.pop(result.ticket)
                    outcomes.append(asdict(result))
                    rec.update(task_results=outcomes)
            frame = {
                "session": session,
                "snapshot": _display_snapshot(ctrl.snapshot(), tickets),
                "results": pending,
                "capture_status": node.feed.rig.latest_status if node.feed.rig else None,
                "truth": node.feed.last,
                "time": rec.seconds(),
            }
            try:
                channel.send(json.dumps(frame, default=list).encode(), socket.MSG_DONTWAIT)
                pending = []
            except BlockingIOError:
                # Only the display frame may be discarded. Retain command results.
                continue
    finally:
        channel.close()
