"""Read-only replay of submitted routes, with the original survey kept fixed."""

from __future__ import annotations

import json
from dataclasses import dataclass
from math import degrees

from PySide6.QtWidgets import QDialog, QTableWidget, QTableWidgetItem, QVBoxLayout

from ..replay import station_executions
from ..scene import line_paths, validate_scene
from .ui import button, label


@dataclass
class Route:
    title: str
    time: float
    scene: dict


def _media_routes(record, events):
    """Join a received 02 to the submitted 03 by session and ticket, never by point count."""
    summary = record.manifest["inspection"]
    root = record.path / "media"
    if "inspections" not in record.manifest:
        saved = json.loads((root / "route.json").read_text(encoding="utf8"))
        yield from _round_routes(saved, summary, events)
        return
    rounds = record.manifest["inspections"]
    if (len(rounds) != summary["rounds"]
            or [r["command_id"] for r in rounds] != summary["command_ids"]):
        raise ValueError("常驻巡检轮次与任务编号不符")
    starts = [e for e in record.streams["events"] if e["stage"] == "inspection"]
    previous_end, identities = -1.0, set()
    for i, row in enumerate(rounds, 1):
        folder = root / f"round-{i:02d}"
        route, wire = folder / "route.json", folder / "wire.jsonl"
        if (row["round"] != i or row["directory"] != str(folder.relative_to(record.path))
                or not folder.resolve().is_relative_to(record.path.resolve())
                or any(p.resolve().parent != folder.resolve() for p in (route, wire))):
            raise ValueError(f"第 {i} 轮航线目录不符")
        saved = json.loads(route.read_text(encoding="utf8"))
        messages = [json.loads(line) for line in wire.read_text(encoding="utf8").splitlines()]
        commands = [m["frame"]["data"] for m in messages if m["receiver"] == "station"]
        # A reconnect may change the client port. The 02/03 pair and session must survive it.
        received, = (e for e in starts if e["round"] == i)
        endpoint = row["endpoint"]
        if (len(commands) != 2 or commands[0] != saved["payload"] or commands[1]["commandNo"] != "03"
                or not commands[1]["id"] == row["command_id"] == endpoint["command_id"]
                or any(not c["id"] or c["clientNo"] != endpoint["client"] or c["type"] != 1 for c in commands)
                or any(received["endpoint"][k] != endpoint[k] for k in ("command_id", "client"))
                or not previous_end < row["start_t"] <= received["t"] < row["end_t"]):
            raise ValueError(f"第 {i} 轮 02/03 记录与会话不符")
        identities.update(c["id"] for c in commands)
        if len(identities) != 2 * i:
            raise ValueError("不同轮次复用了 02/03 身份")
        previous_end = row["end_t"]
        yield from _round_routes(saved, row, events, f"第 {i} 轮 · ", received["t"])


def _round_routes(saved, inspection, events, label="", first=0.0):
    """Preserve actual submission times and separately named point/photo identifiers."""
    payload = saved["payload"]
    if payload["commandNo"] != "02" or payload["clientNo"] != inspection["endpoint"]["client"]:
        raise ValueError("02 原航线不属于本轮会话")
    original = [
        {
            "index": p["index"],
            "x": p["x"],
            "y": p["y"],
            "z": p["z"],
            "yaw_deg": p["forwardAngle"],
            "photo_no": p["photoNo"],
            "camera_angle": p["cameraAngle"],
        }
        for p in payload["taskPoints"]
    ]
    # The first route covers the initial cursor before any handshake is logged.
    yield label + "02 原航线", 0.0 if inspection.get("round", 1) == 1 else first, original
    if inspection["ticket"] is None:
        return
    (submitted,) = (e for e in events if e["ticket"] == inspection["ticket"])
    points = saved["points"]
    sent = [{k: v for k, v in p.items() if k not in ("pointNo", "photoNo")} for p in points]
    if (not first <= submitted["t"] <= inspection.get("end_t", float("inf"))
            or sent != submitted["points"] or [p["photoNo"] for p in points] != submitted["photo_nos"]):
        raise ValueError("02 适配副本与 03 实际提交不符")
    executed = [
        {
            "index": p["pointNo"],
            "x": p["x"],
            "y": p["y"],
            "z": p["z"],
            "yaw_deg": degrees(p["yaw"]),
            "photo_no": p["photoNo"],
            "inspection": p["is_inspection"],
            "continue_window": p["continue_window"],
            "tag_id": p["calibration_tag_id"] if p["is_calibration"] else None,
        }
        for p in points
    ]
    yield label + f"03 执行 #{submitted['ticket']}", submitted["t"], executed


def _station_routes(record, events, scene):
    """Older ground_station records contain the full copy only on the submission event."""
    executions = station_executions(record.manifest, events)
    yield "初始场景", 0.0, scene["waypoints"]
    for execution, event in zip(executions, events, strict=True):
        points = execution["points"]
        request = execution.get("request", {})
        if numbers := request.get("photo_nos"):
            points = [dict(p, photo_no=number) for p, number in zip(points, numbers, strict=True)]
        title = f"ground_station 执行 #{execution['ticket']}"
        if "number" in request:
            title += f" · 请求 #{request['number']}"
        yield title, event["t"], points


def replay_routes(record, scene):
    """Prepare display copies once. Route changes cannot move floor tape or modify the record."""
    events = [e for e in record.streams.get("events", ()) if e["stage"] == "submitted"]
    if record.manifest.get("inspection"):
        source = _media_routes(record, events)
    elif record.manifest.get("executions") or (record.manifest.get("station_id") and events):
        source = _station_routes(record, events, scene)
    else:
        return []
    lines = scene["lines"] if scene.get("layout_hash") else [
        dict(
            points=points.tolist(),
            **{k: line[k] for k in ("color", "width", "defects") if k in line},
        )
        for line, points in zip(scene["lines"], line_paths(scene), strict=True)
    ]
    routes = []
    for title, time, points in source:
        view = dict(scene, lines=lines, waypoints=points)
        view.pop("segments", None)
        validate_scene(view)
        routes.append(Route(title, time, view))
    return routes


def _point_text(point, index):
    text = (
        f"点 {point.get('index', index + 1)}    ({point['x']:g}, {point['y']:g}, {point['z']:g}) m"
        f"    航向 {point.get('yaw_deg', 0):g}°"
    )
    flags = []
    if "camera_angle" in point:
        flags.append(f"相机 {point['camera_angle']:g}°")
    if "photo_no" in point:
        flags.append(f"照片 {point['photo_no']}")
    if point.get("inspection"):
        flags.append("巡检")
    if point.get("tag_id") is not None:
        flags.append(f"Tag {point['tag_id']}")
    if point.get("continue_window"):
        flags.append("续窗")
    return text + "\n" + "    ".join(flags)


def compare_routes(parent, routes):
    """Show revisions side by side, keeping point identifiers distinct from row order."""
    dialog = QDialog(parent)
    dialog.setWindowTitle("A · 航点对照")
    layout = QVBoxLayout(dialog)
    layout.addWidget(label("按航点顺序排列，坐标依次为 X、Y、Z。列标题标出提交时刻。"))
    table = QTableWidget(max(len(r.scene["waypoints"]) for r in routes), len(routes), dialog)
    layout.addWidget(table)
    table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
    table.setAlternatingRowColors(True)
    for col, route in enumerate(routes):
        title = f"{route.title}    {route.time:.6f} s" if col else route.title
        table.setHorizontalHeaderItem(col, QTableWidgetItem(title))
        for i, point in enumerate(route.scene["waypoints"]):
            table.setItem(i, col, QTableWidgetItem(_point_text(point, i)))
    # Size after inheriting the workbench font, including on mixed-DPI desktops.
    table.ensurePolished()
    table.resizeColumnsToContents()
    table.resizeRowsToContents()
    width = table.horizontalHeader().length() + table.verticalHeader().sizeHint().width()
    height = table.verticalHeader().length() + table.horizontalHeader().sizeHint().height()
    table.horizontalHeader().setStretchLastSection(True)
    layout.addWidget(button("关闭", dialog.accept))
    screen = dialog.screen().availableGeometry()
    em = table.fontMetrics().height()
    dialog.resize(
        min(int(screen.width() * 0.9), width + 3 * em), min(int(screen.height() * 0.85), height + 5 * em)
    )
    dialog.exec()
    dialog.deleteLater()
