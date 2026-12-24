"""One V5 owner in a private SITL namespace, with a fixed JSON command vocabulary.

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

from .isolation import verify_sockets


def _configure(mission, points, tags, number):
    """Use the simulation service's own save and readback transaction before dispatch."""
    from correction_service.config import parse_tag_csv

    from correction_interfaces.srv import ConfigureTags

    node = mission.node
    required = {p.calibration_tag_id for p in points if p.is_calibration}
    if not required:
        if tags:
            raise ValueError("无校准任务不能修改 Tag 表")
        return
    status = node.tag
    if not status or not status.service_available or status.active or status.automatic_owner:
        raise ValueError("仿真校准服务未就绪或正忙")
    if not tags:
        if not required.issubset(status.configured_tag_ids):
            raise ValueError("仿真标记缓存缺少本次所需 ID")
        mission.rec.event("tag_cache", "采用本会话校准缓存", ids=list(status.configured_tag_ids))
        return
    if required != set(map(int, tags)):
        raise ValueError("航线必须完整指定本次所需 Tag")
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


def _dispatch(mission, command):
    """Keep motion requests on the production V5 controller. Never dispatch arbitrary RPC."""
    from ground_station_core.models import WaypointFlightStrategy
    from ground_station_core.waypoint_io import Waypoint

    ctrl, node, rec = mission.ctrl, mission.node, mission.rec
    op = command["op"]
    if op == "takeoff":
        if ctrl.snapshot().armed:
            raise ValueError("已在执行飞行，拒绝重复起飞")
        mission._gate()
        if command["profile"][0] != WaypointFlightStrategy.STRAIGHT:
            raise ValueError("联动场景仅开启直线策略，请使用独立实验验证巡线和避障")
        return ctrl.request_takeoff(command["height"], *command["profile"])
    if op == "land":
        return ctrl.request_land()
    if op == "hover":
        return ctrl.request_hover()
    if op == "motion":
        return ctrl.adjust_velocity(*command["velocity"])
    if op != "waypoints":
        raise ValueError("隔离区不支持该操作")
    points = tuple(Waypoint(*p) for p in command["points"])
    if command["profile"][0] != WaypointFlightStrategy.STRAIGHT or command["search"]:
        raise ValueError("联动只支持直线和不寻码任务")
    before = ctrl.snapshot()
    if not before.armed or not before.control_authority or before.navigation_frame != "odom":
        raise ValueError("须先起飞并持有控制权，使用 odom 航点")
    verify_sockets(mission.stack.processes, ctrl, node)
    _configure(mission, points, command["tags"], command["number"])
    after = ctrl.snapshot()
    if (
        not after.armed
        or not after.control_authority
        or after.endpoint_conflict
        or before.active_command_sequence != after.active_command_sequence
    ):
        raise ValueError("核对标记时任务或租约发生变化")
    ticket = ctrl.request_waypoints(points, *command["profile"], command["photo_nos"])
    node.points = route_rows(points)
    node.waypoint, node.last_leg = -1, None
    rec.event("submitted", "V5 提交执行副本", ticket=ticket, request=command, points=node.points)
    rec.update(
        executions=[
            *rec.manifest.get("executions", []),
            {"ticket": ticket, "request": command, "points": node.points},
        ]
    )
    return ticket


def serve(mission, fd, session):
    """Return complete telemetry snapshots and ordered receipts, until STOP or parent EOF."""
    ctrl, rec, node = mission.ctrl, mission.rec, mission.node
    if not session or mission.options["inspection"] or mission.options["strategy"] != "straight":
        raise ValueError("自动巡检和 V5 不能同时控制")
    rec.update(station_id=session, driver="v5", reproduce=None)
    channel = socket.socket(fileno=fd)
    last = sequence = 0
    tickets = {}
    outcomes = []
    pending = []
    next_frame = 0
    try:
        mission.start()
        rec.event("ready", "V5 就绪，等待人工操作", station_id=session)
        while True:
            mission.stack.check()
            if node.feed.error or mission.telemetry.error:
                raise RuntimeError(node.feed.error or str(mission.telemetry.error))
            if select.select([channel], [], [], 0.01)[0]:
                packet = channel.recv(262144)
                if not packet:
                    raise ConnectionError("V5 已断开")
                request = json.loads(packet)
                if request["session"] != session or request["number"] <= last:
                    raise ValueError("会话 ID 或命令序号无效")
                last = request["number"]
                if request["op"] == "inject":
                    node.feed.schedule.inject(request["action"], request["duration_s"])
                    continue
                if request["op"] == "stop":
                    rec.event("stop", "V5 主动停止仿真")
                    for result in outcomes:
                        if not result["success"]:
                            return "failed", result["message"]
                    if ctrl.snapshot().armed or tickets:
                        return "cancelled", "V5 在飞行或命令执行中结束会话"
                    return "complete", None
                try:
                    ticket = _dispatch(mission, request)
                    if ticket is not None:
                        tickets[ticket] = last
                    rec.event("request", request["op"], ticket=ticket, number=last)
                except (ValueError, RuntimeError, TimeoutError) as exc:
                    rec.event("rejected", str(exc), request=request)
                    rejection = {
                        "ticket": last,
                        "command": request["op"],
                        "success": False,
                        "message": str(exc),
                    }
                    pending.append(rejection)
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
                "snapshot": asdict(ctrl.snapshot()),
                "results": pending,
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
