"""Recording-only line overlays. The controller and vision module do not import this file."""

from __future__ import annotations

import math
from bisect import bisect_right
from collections import defaultdict

import numpy as np

from ..camera import Projection
from ..recording import TIME
from .audit import CONTROL, FOLLOW, world_line
from .collect import LABELS


def virtual_segment(record, t):
    """Locate the current raw geometry in physical axes along this leg, including its gaps."""
    if record is None or not record.streams.get("line"):
        return None
    row = record.at("line", t)
    ref = record.at("reference", t)
    if not row or row["event"] not in FOLLOW or not ref or ref.get("calibration"):
        return None
    i = ref.get("waypoint")
    points = record.manifest["scene"]["waypoints"]
    if not isinstance(i, int) or not 0 < i < len(points):
        return None
    geometry = world_line(record, row, t)
    if geometry is not None:
        centre, vector = geometry
        ends = np.array([[p["x"], p["y"]] for p in points[i - 1 : i + 1]])
        return centre + np.outer((ends - centre) @ vector, vector)
    return None


def _pixels(record, frame):
    """Project at exposure time through the recorded image model, including any residual distortion."""
    t = frame["t"]
    segment = virtual_segment(record, t)
    if segment is None:
        return []
    z = record.manifest["scene"]["ground_z"]
    pose = record.at("truth", t, 0.020)
    if not pose:
        return []
    # Legacy records predate image correction and always contain raw frames.
    view = record.manifest.get("image_camera", record.manifest["camera"])
    camera = Projection(pose["pose"], view, z)
    # Limit the projection to the actual viewing frustum. Extrapolating a
    # distorted lens polynomial many metres off screen can fold it back in.
    bounds, _ = camera.footprint()
    if not len(bounds):
        return []
    v = segment[1] - segment[0]
    if np.linalg.norm(v) < 0.01:
        return []
    v /= np.linalg.norm(v)
    along = (bounds - segment[0]) @ v
    points = segment[0] + np.outer(np.linspace(along.min(), along.max(), 81), v)
    pixels = camera.project(np.column_stack([points, np.full(len(points), z)]))
    return pixels.tolist() if np.isfinite(pixels).all() else []


def image_result(record, frame):
    """Detector spans belong to the exact source image. The extension is causal at exposure."""
    rows = record.streams.get("line_image", ())
    if not rows:
        return None
    i = bisect_right(rows, frame["t"], key=TIME) - 1
    row = rows[i] if i >= 0 and rows[i]["frame"] == frame["frame"] else {}
    reply = row.get("reply", {})
    metrics = row.get("metrics", {})
    pixels = _pixels(record, frame)
    if not row and not pixels:
        return None
    label = "检测" if reply.get("geometry") else row.get("reason", reply.get("reason", "外推"))
    if metrics.get("valid") and metrics.get("quality") is not None:
        label += f" · 观测质量 {metrics['quality']:.2f}"
        if metrics.get("assisted"):
            label += " · 历史辅助"
    if row and not row.get("sent"):
        label += " · 未送达"
    return {
        "kind": "line",
        "valid": bool(reply.get("geometry") and row.get("sent")),
        "reason": label,
        "quality": metrics.get("quality"),
        "estimate": {
            "segments": metrics.get("segments", []),
            "track_confidence": metrics.get("track_confidence"),
            "assisted": metrics.get("assisted"),
            "extension": pixels,
            "geometry": reply.get("geometry"),
            "label": label,
        },
    }


def status(record, t):
    """Use decision time for applied values. Never display a held pre-Tag residual as current."""
    if record is None or t is None:
        return {}
    row = record.at("line", t)
    if not row:
        return {}
    event = row["event"]
    result = {
        "巡线状态": LABELS.get(event, "观测已采用" if event == "observed" else event),
        "巡线相机": row["camera"],
        "航段 / revision": f"{row['segment']} / {row['revision']}",
    }
    if event in CONTROL:
        result.update(
            {
                "控制采用 m": row["shift_m"],
                "附加速度 m/s": row["velocity"],
                "附加加速度 m/s²": row["acceleration"],
                "观测说明": row["reason"],
            }
        )
    if event in FOLLOW:
        result.update(
            {
                "线剩余偏差 m": row["residual_m"],
                "到线横向误差 m": row["error_m"],
                "方向误差 °": math.degrees(row["heading_rad"]),
                "位置 / 方向可信度": " / ".join(f"{v:.3f}" for v in row["qualities"]),
                "观测年龄 s": row["age_s"],
                "外推距离 m": row["distance_m"],
                "累计航程 m": row["travel_m"],
                "支撑跨度 m": row["span_m"],
            }
        )
    return result


def curves(record):
    """Return separate measured, geometric and commanded quantities, in SI units."""
    values = defaultdict(list)
    for row in record.streams.get("line", ()):
        follow = row["event"] in FOLLOW
        for key in ("residual_m", "error_m", "heading_rad", "shift_m"):
            show = row["event"] in CONTROL if key == "shift_m" else follow
            values[key].append((row["t"], row[key] if show else None))
        for index, key in enumerate(("position_quality", "direction_quality")):
            values[key].append((row["t"], row["qualities"][index] if follow else None))
    # Compare with straight even if it has no vision stream. Use the same sign
    # as error_m (displacement towards the line, positive to the vehicle's left along the leg).
    points = record.manifest["scene"]["waypoints"]
    for ref in record.streams.get("reference", ()):
        i = ref.get("waypoint", -1)
        truth = record.at("truth", ref["t"], 0.020)
        value = None
        if truth and i is not None and 0 < i < len(points) and not ref.get("calibration"):
            a, b = points[i - 1 : i + 1]
            dx, dy = b["x"] - a["x"], b["y"] - a["y"]
            x, y = truth["pose"][:2]
            if math.hypot(dx, dy) > 0.02:
                value = (dy * (x - a["x"]) - dx * (y - a["y"])) / math.hypot(dx, dy)
        values["toward_path_m"].append((ref["t"], value))
    return values
