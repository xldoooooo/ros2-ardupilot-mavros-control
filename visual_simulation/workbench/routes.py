"""Read-only replay of submitted routes, with the original survey kept fixed."""

from __future__ import annotations

import json
from dataclasses import dataclass
from math import degrees

from PySide6.QtWidgets import QDialog, QTableWidget, QTableWidgetItem, QVBoxLayout

from ..scene import line_paths, validate_scene
from .ui import button, label


@dataclass
class Route:
    title: str
    time: float
    scene: dict


def _media_routes(record, events):
    """Join a received 02 to the submitted 03 by session and ticket, never by point count."""
    inspection = record.manifest["inspection"]
    saved = json.loads((record.path / "media/route.json").read_text(encoding="utf8"))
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
    yield "02 原航线", 0.0, original
    if inspection["ticket"] is None:
        return
    (submitted,) = (e for e in events if e["ticket"] == inspection["ticket"])
    points = saved["points"]
    sent = [{k: v for k, v in p.items() if k not in ("pointNo", "photoNo")} for p in points]
    if sent != submitted["points"] or [p["photoNo"] for p in points] != submitted["photo_nos"]:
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
    yield f"03 执行 #{submitted['ticket']}", submitted["t"], executed


def _station_routes(record, events, scene):
    """Older V5 records contain the full copy only on the submission event."""
    executions = {item["ticket"]: item["points"] for item in record.manifest.get("executions", [])}
    yield "初始场景", 0.0, scene["waypoints"]
    for event in events:
        ticket = event["ticket"]
        points = executions.pop(ticket) if ticket in executions else event["points"]
        yield f"V5 执行 #{ticket}", event["t"], points
    if executions:
        raise ValueError("清单有执行副本但缺少对应的 submitted 时间")


def replay_routes(record, scene):
    """Prepare display copies once. Route changes cannot move floor tape or modify the record."""
    events = [e for e in record.streams.get("events", ()) if e["stage"] == "submitted"]
    if record.manifest.get("inspection"):
        source = _media_routes(record, events)
    elif record.manifest.get("executions") or (record.manifest.get("station_id") and events):
        source = _station_routes(record, events, scene)
    else:
        return []
    lines = [
        dict(
            points=points.tolist(),
            **{k: line[k] for k in ("color", "width") if k in line},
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
