"""Offline comparison of immutable SITL, DataFlash and station observations.
No ROS graph, simulator, aircraft client, image decoder or display timeline is started.
All signed differences are B transformed into the coordinate system of A, minus A.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import io
import json
import math
from bisect import bisect_right
from collections import Counter
from itertools import pairwise
from pathlib import Path

import numpy as np

from ground_station_core.qt_ui.twin_telemetry import blend_pose

from ..coordinates import quaternion, wrap
from ..metrics import MAX_ALIGNMENT_S, _legs, aligned_time, stats
from ..phases import phases
from ..recording import TIME, file_digest
from ..sitl.study import _angle
from ..ue.StrawberrySim.Source.storage_guard import LOCAL, reserve
from .registration import Alignment
from .replay import Replay, _valid, _vector

# A common 20 Hz analysis grid is independent of source sampling and of UE display rate.
STEP_S = .05
# The source stamps have nanosecond precision. Remove only sub-nanosecond float roundoff.
ROUNDING_S = .5e-9
ERRORS = (
    "dx_m", "dy_m", "dz_m", "xy_m", "position_m", "along_m", "left_m", "yaw_deg", "attitude_deg",
    "velocity_m_s", "acceleration_m_s2", "a_reference_m", "b_reference_m", "a_tracking_m", "b_tracking_m",
    "a_ekf_xy_m", "b_ekf_xy_m", "a_drift_xy_m", "b_drift_xy_m",
)


def _digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, allow_nan=False).encode()).hexdigest()


class _Trace:
    """Read measured brackets in native record seconds, without hold-last or extrapolation."""

    def __init__(self, source, flight):
        if type(flight) is not int or flight < 1:
            raise ValueError("BIN 航次从 1 开始")
        path = Path(source).expanduser()
        replay = Replay(path, flight - 1)
        self.record = record = replay.record
        self.rows, cuts = replay._rows, set(replay._breaks)
        self.truth = replay.kind == "truth"
        frame = "scene_enu" if self.truth else "fcu_local"
        session, map_id = replay.session_id, ""
        kind = "fcu_ekf"
        self.frozen = {}
        if record:
            m = record.manifest
            if m.get("status") == "running" or any(
                e.get("stage") == "clock_step" for e in record.streams.get("events", ())
            ):
                raise ValueError("请使用已结束且没有跨时钟跳变的记录")
            if self.truth:
                kind = "sitl_fdm" if m["mode"] == "sitl" else "scripted"
            hashes = {f: file_digest(record.path / f) for f in ("manifest.json", "timeline.jsonl")}
            self.frozen = {k: _digest(m[k]) for k in ("seed", "experiment", "stack", "code", "assets") if k in m}
            self.frozen["scene"] = _digest({k: v for k, v in m["scene"].items() if k != "waypoints"})
        else:
            hashes = {"input": file_digest(path)}
            if replay._snapshots:
                kind = "station_estimate"
                self.rows, cuts, (session, frame, map_id) = replay.station_samples()
        if flight != 1 and (record or replay._snapshots):
            raise ValueError("仅原始 BIN 可指定 ARM 航次")
        intervals = [b["t"] - a["t"] for a, b in pairwise(self.rows)]
        if not intervals or min(intervals) <= 0 or not any(_valid(r) for r in self.rows):
            raise ValueError("至少需要两个严格递增的采样时刻和有效位姿")
        # Truth follows metrics' ±20 ms policy. Slower estimator streams get one measured
        # nominal period plus that tolerance. Replay already cuts lane changes and resets.
        period = float(np.median(intervals))
        limit = 2 * MAX_ALIGNMENT_S if self.truth else period + MAX_ALIGNMENT_S
        cuts.update(i for i, dt in enumerate(intervals, 1) if dt > limit)
        self.cuts = sorted(cuts)
        self.end = self.rows[-1]["t"]
        self.info = {
            "kind": kind, "session_id": session, "frame_id": frame, "map_id": map_id,
            "clock": {"fcu_ekf": "fcu_log", "station_estimate": "ros_status",
                      "sitl_fdm": "SITL", "scripted": "sample"}[kind],
            "source_sha256": hashes, "inputs_sha256": self.frozen, "segments": len(cuts) + 1,
            "period_s": period, "gap_limit_s": limit, "rows": len(self.rows),
            "first_t_s": self.rows[0]["t"], "last_t_s": self.end,
            "first_stamp_ns": str(self.rows[0].get("stamp_ns", "")),
        }
        if record:
            self.info.update(status=m.get("status"), git=m.get("code", {}).get("git"))
        elif replay._snapshots:
            self.info.update(packets=len(replay._rows), binding_sha256=_digest(replay.binding))
        else:
            self.info["arm"] = flight

    def sample(self, t):
        """Return one measured state or an interpolation only between valid neighbours."""
        i = bisect_right(self.rows, t + ROUNDING_S, key=TIME) - 1
        if i < 0 or t > self.end + ROUNDING_S or not _valid(self.rows[i]):
            return None
        a = b = self.rows[i]
        segment = bisect_right(self.cuts, i)
        u = 0.
        if abs(a["t"] - t) > ROUNDING_S:
            if segment < len(self.cuts) and self.cuts[segment] == i + 1:
                return None
            b = self.rows[i + 1]
            if not _valid(b) or self.truth and max(t - a["t"], b["t"] - t) > MAX_ALIGNMENT_S:
                return None
            u = (t - a["t"]) / (b["t"] - a["t"])
        velocity = None
        if _vector(a.get("velocity")) and _vector(b.get("velocity")):
            velocity = [x + (y - x) * u for x, y in zip(a["velocity"], b["velocity"], strict=True)]
        return {
            "pose": blend_pose(a["pose"], b["pose"], u), "velocity": velocity, "segment": segment + 1,
            "a": a, "b": b, "fraction": u,
        }

    def acceleration(self, t, point, step):
        """Centred velocity difference on each flight's own time axis, also in progress mode."""
        before, after = self.sample(t - step / 2), self.sample(t + step / 2)
        if all(p and p["velocity"] and p["segment"] == point["segment"] for p in (before, point, after)):
            return [(y - x) / step for x, y in zip(before["velocity"], after["velocity"], strict=True)]
        return None

    def reference(self, t):
        if self.record:
            return self.record.at("reference", t, MAX_ALIGNMENT_S)
        return None

    def evidence(self, t, point, row, prefix, baseline):
        """Separate physical distance to the reference, controller tracking and own EKF drift."""
        a, b = point["a"], point["b"]
        row.update({prefix + "segment": point["segment"], prefix + "lane": a.get("lane"),
                    prefix + "lo_ns": str(a.get("stamp_ns", "")), prefix + "hi_ns": str(b.get("stamp_ns", "")),
                    prefix + "lo_source_s": a.get("source_s"), prefix + "hi_source_s": b.get("source_s"),
                    prefix + "fraction": point["fraction"]})
        if not self.record:
            if a.get("reference") and t - a["t"] <= MAX_ALIGNMENT_S:
                row[prefix + "reference_t_s"] = a["t"]
                row[prefix + "tracking_m"] = math.dist(a["pose"][:3], a["reference"])
            return
        ref = self.reference(t)
        if ref and _vector(ref.get("pose"), 6):
            target = ref["pose"][:3]
            physical = self.sample(ref["t"])
            if physical and physical["segment"] == point["segment"] and self.truth:
                row[prefix + "reference_t_s"] = ref["t"]
                row[prefix + "reference_m"] = math.dist(physical["pose"][:3], target)
            # Both rows originate in one TrackingSample callback. Current records retain
            # sequence only on reference, with the same arrival and stamp on both rows.
            control = self.record.at("control", ref["t"], 0.)
            if (control and ref.get("stamp_ns") is not None and control.get("stamp_ns") == ref["stamp_ns"]
                    and all(control[k] == ref[k] for k in ("seq", "arrival_ns") if k in control and k in ref)
                    and _vector(control.get("position"))):
                row[prefix + "tracking_m"] = math.dist(control["position"], target)
        ekf = self.record.at("ekf", t, MAX_ALIGNMENT_S) if self.truth else None
        if not ekf or not _valid(ekf):
            baseline.pop(prefix, None)
            return
        physical = self.sample(ekf["t"])
        if not physical or physical["segment"] != point["segment"]:
            baseline.pop(prefix, None)
            return
        delta = [ekf["pose"][i] - physical["pose"][i] for i in (0, 1)]
        row[prefix + "ekf_t_s"] = ekf["t"]
        row[prefix + "ekf_xy_m"] = math.hypot(*delta)
        if prefix in baseline:
            row[prefix + "drift_xy_m"] = math.dist(delta, baseline[prefix])
        else:
            baseline[prefix] = delta


def _execution(trace, number):
    """Select by submission ordinal. A station's initial scene may describe a different route."""
    if trace.info["kind"] != "sitl_fdm" or trace.info["status"] != "complete":
        raise ValueError("自动对齐需要两份已完成的 SITL 记录。跨域对比请显式给出时间锚点和坐标依据")
    record = trace.record
    events = [e for e in record.streams["events"] if e["stage"] == "submitted"]
    _, routes, _ = _legs(record)
    if not 1 <= number <= len(events) or len(events) != len(routes):
        raise ValueError("找不到对应执行序号的实际提交航线")
    event = events[number - 1]
    start = event["t"]
    stop = events[number]["t"] if number < len(events) else math.inf
    last = next((r for r in reversed(record.streams["reference"])
                 if start <= r["t"] < stop and r.get("waypoint", -1) >= 0 and _valid(r)), None)
    if not last or not routes[number - 1]:
        raise ValueError("该次提交没有有效的航点执行参考")
    route = routes[number - 1]
    request = event.get("request", {})
    if request.get("navigation") and request["navigation"][0] != "odom":
        raise ValueError("任务使用独立地图，不能把地图航段直接当作场景 ENU，请显式提供坐标依据")
    manifest = record.manifest
    # A new lease can reuse a local ticket. Do not borrow the previous command's outcome.
    results = [r["success"] for r in manifest.get("task_results", ()) if r.get("command") == "waypoints"
               and r.get("ticket") == event.get("ticket") and r.get("final")
               and all(r.get(k) == request[k] for k in ("number", "lease_generation") if k in request)]
    if results and not all(results):
        raise ValueError("航点任务终态失败，无法作为同任务基线")
    trace.info.update(route_sha256=_digest(route), profile_sha256=_digest(request.get("profile")),
                      terminal_success=results[0] if len(results) == 1 else None)
    return start, last["t"], route


def _calibrations(trace, start, stop):
    """Only an identity-matched, fused correction may supply a post-correction state."""
    record = trace.record
    if not trace.truth or not any(r.get("job") and start <= r["t"] <= stop for r in record.streams["events"]):
        return None
    jobs = []
    for job in phases(record)["jobs"]:
        times = job["times"]
        if not start <= times["start"] <= stop:
            continue
        trusted = job["identity_matched"] and times["fused"] is not None and times["fused"] <= stop
        hover = job["hover"] or {}
        stable = hover.get("stable") or {}
        jobs.append({
            "tag_id": job["tag_id"], "processed": job["detections"], "accepted": job["accepted"],
            "seen_ids": job["seen"], "active_s": times["active"], "fused_s": times["fused"],
            "identity_matched": job["identity_matched"], "before": (hover.get("before") or {}).get("errors"),
            "after": stable.get("errors") if trusted and stable.get("t", math.inf) <= stop else None,
        })
    return jobs or None


def _direction(route, leg):
    if not 0 < leg < len(route):
        return None  # Progress for the first target is always 1. Its predecessor is unknown.
    dx, dy = [route[leg][axis] - route[leg - 1][axis] for axis in ("x", "y")]
    length = math.hypot(dx, dy)
    return (dx / length, dy / length) if length else None


def _pair(a, b, ta, tb, route, by_progress, highest):
    """Use the first crossing of each directed leg. Holds do not count as repeated trials."""
    row = {"a_t_s": ta, "b_t_s": tb, "gap": ""}
    if not route:
        return row
    ref = a.reference(ta)
    leg = ref.get("waypoint", -1) if ref else -1
    if by_progress:
        row["b_t_s"] = None
        progress = ref.get("progress") if ref else None
        if not _direction(route, leg) or progress is None or not math.isfinite(progress):
            return dict(row, gap="no_directed_leg")
        if progress <= highest.get(leg, -1.):
            return dict(row, gap="repeat_progress")
        highest[leg] = progress
        ta = row["a_t_s"] = ref["t"]
        tb = row["b_t_s"] = aligned_time(a.record, b.record, ta, by_progress=True)
        row["progress"] = progress
    other = b.reference(tb) if tb is not None else None
    if by_progress and other and other["t"] < tb:
        # First-crossing interpolation alone cannot detect a missing reference interval.
        candidates = b.record.streams["reference"]
        i = bisect_right(candidates, tb, key=TIME)
        if (i == len(candidates) or candidates[i]["t"] - tb > MAX_ALIGNMENT_S
                or not _valid(candidates[i]) or candidates[i].get("waypoint") != leg
                or not _vector([other.get("progress"), candidates[i].get("progress")], 2)
                or not other["progress"] <= progress <= candidates[i]["progress"]):
            return dict(row, gap="reference_gap")
    if leg >= 0 and other and other.get("waypoint") == leg:
        row["waypoint"] = leg + 1
    elif by_progress:
        row["gap"] = "no_progress_match"
    return row


def _measure(row, a, b, p, q, transform, route, step):
    """Rotate velocities and accelerations as free vectors. Leave the recordings untouched."""
    left, right = p["pose"], transform.pose(q["pose"])
    dx, dy, dz = [right[i] - left[i] for i in range(3)]
    rotations = [np.array([quaternion(*pose[3:])]) for pose in (left, right)]
    row.update(dx_m=dx, dy_m=dy, dz_m=dz, xy_m=math.hypot(dx, dy), position_m=math.hypot(dx, dy, dz),
               yaw_deg=math.degrees(wrap(right[5] - left[5])), attitude_deg=float(_angle(*rotations)[0]))
    if direction := _direction(route, row.get("waypoint", 0) - 1):
        x, y = direction
        row.update(along_m=x * dx + y * dy, left_m=x * dy - y * dx)
    if p["velocity"] and q["velocity"]:
        row["velocity_m_s"] = math.dist(p["velocity"], transform.vector(q["velocity"]))
        first = a.acceleration(row["a_t_s"], p, step)
        second = b.acceleration(row["b_t_s"], q, step)
        if first and second:
            row["acceleration_m_s2"] = math.dist(first, transform.vector(second))


def _statistics(rows, name):
    values = [r[name] for r in rows if name in r]
    if not values:
        return None
    result = stats(abs(value) for value in values)
    result.update(mean=math.fsum(values) / len(values), coverage=len(values) / len(rows))
    return result


def _observations(directory, info):
    """Read independent P10 detections only within this actual submission's exposure window."""
    root = Path(directory)
    meta = json.loads((root / "summary.json").read_text())
    path = root / "details.jsonl"
    if (meta["source"] != "sitl" or meta["index_sha256"] != info["source_sha256"]["manifest.json"]
            or meta.get("details_sha256") != file_digest(path)):
        raise ValueError("视频来源与航次或检测明细摘要不符，请用本轮原片重新生成 P10 对照")
    rows = []
    rejected = Counter()
    with path.open() as stream:
        for item in map(json.loads, stream):
            image, result = item["image"], item["result"]
            if not info["anchor_s"] <= image["t"] <= info["end_s"]:
                continue
            reason = result.get("reason") or item["match"].get("reason")
            if reason or "detections" not in result or type(image.get("exposure_ns")) is not int:
                rejected[reason or "missing_measurement"] += 1
                continue
            elapsed = image["t"] - info["anchor_s"]
            fps = image["fps"]
            if not math.isfinite(fps) or fps <= 0 or (rows and elapsed <= rows[-1]["elapsed_s"]):
                raise ValueError("检测记录的帧率无效或曝光时序不递增")
            rows.append({"seq": image["seq"], "exposure_ns": image["exposure_ns"], "elapsed_s": elapsed,
                         "fps": fps, "tags": sorted(result["detections"]), "line": result.get("line_status"),
                         "panels": sorted(result["plate_detections"]) if "plate_detections" in result else None})
    return meta, rows, dict(rejected)


def _vision(paths, a, b):
    """Pair mutual nearest actual exposures. Detector disagreement is not a ground-truth error."""
    ma, left, ra = _observations(paths[0], a)
    mb, right, rb = _observations(paths[1], b)
    if any(ma.get(k) != mb.get(k) for k in ("camera_id", "rig_hash", "image_camera", "pose_stream")):
        raise ValueError("两侧视频镜头、装配、标定或位姿依据不一致")

    def nearest(rows, t):
        i = bisect_right(rows, t, key=lambda row: row["elapsed_s"])
        choices = rows[max(0, i - 1):i + 1]
        distance = [abs(row["elapsed_s"] - t) for row in choices]
        if not distance or len(distance) == 2 and abs(distance[0] - distance[1]) <= ROUNDING_S:
            return None
        return choices[distance.index(min(distance))]

    pairs = []
    for x in left:
        y = nearest(right, x["elapsed_s"])
        if y is None or nearest(left, y["elapsed_s"]) is not x:
            continue
        delta = y["elapsed_s"] - x["elapsed_s"]
        if abs(delta) > .5 / max(x["fps"], y["fps"]) + ROUNDING_S:
            continue
        pairs.append({"a": x, "b": y, "delta_ms": delta * 1000})
    counts = {}
    for key in ("tags", "line", "panels"):
        measured = [(p["a"][key], p["b"][key]) for p in pairs
                    if p["a"][key] is not None and p["b"][key] is not None]
        counts[key] = {"compared": len(measured), "different": sum(x != y for x, y in measured)}
        if key != "line":
            counts[key]["both_empty"] = sum(not x and not y for x, y in measured)
    return {"camera_id": ma["camera_id"], "pose_stream": ma["pose_stream"], "pairs": pairs,
            "details_sha256": [ma["details_sha256"], mb["details_sha256"]], "matched": len(pairs),
            "unpaired": [len(left) - len(pairs), len(right) - len(pairs)], "rejected": [ra, rb],
            "abs_delta_ms": stats(abs(p["delta_ms"]) for p in pairs), "counts": counts}


def compare(left, right, *, align="event", execution=1, flight_a=1, flight_b=1, anchors=None,
            b_to_a: Alignment | None = None, basis="", step_s=STEP_S, duration_s=None, vision=None):
    """Return an audit summary and CSV rows. Execution and ARM indices are one-based.
    Explicit anchors use native t, or elapsed source-stamp time for station snapshots.
    """
    if align not in ("event", "progress", "anchors") or not math.isfinite(step_s) or step_s < 1e-9:
        raise ValueError("对齐方式或采样间隔无效")
    if type(execution) is not int or execution < 1:
        raise ValueError("执行序号从 1 开始")
    if duration_s is not None and (not math.isfinite(duration_s) or duration_s <= 0):
        raise ValueError("分析时长必须为有限正数")
    if align == "anchors":
        if (not _vector(anchors, 2) or not b_to_a or not _vector(b_to_a.xyz)
                or not math.isfinite(b_to_a.yaw) or not basis.strip() or execution != 1):
            raise ValueError("显式对齐需两个时间锚点、B 到 A 平移和偏航及依据说明，不指定执行序号")
    elif anchors is not None or b_to_a is not None or basis:
        raise ValueError("提供外部时空依据时请使用 anchors 对齐")
    if vision is not None and (align != "event" or len(vision) != 2):
        raise ValueError("两份 P10 视频检测对照需使用 event 对齐")
    a, b = _Trace(left, flight_a), _Trace(right, flight_b)
    warnings = ["跨航次差值不能单独归因于控制器或观察端。仿真真值仅属于本次虚拟飞机，实机没有独立真值。"]
    route = []
    if align == "anchors":
        start_a, start_b = anchors
        end_a, end_b = a.end, b.end
        if not a.sample(start_a) or not b.sample(start_b):
            raise ValueError("时间锚点不在有效测量段内，请核实各自的记录秒")
        warnings.append("探索性对照，任务同一性和配准未经独立核验。单对锚点仅校正时间偏移，时钟漂移未知。")
    else:
        start_a, end_a, route = _execution(a, execution)
        start_b, end_b, other_route = _execution(b, execution)
        if route != other_route or a.frozen["scene"] != b.frozen["scene"]:
            raise ValueError("场景或实际提交的有序航线不同，不能自动对齐")
        b_to_a = Alignment((0., 0., 0.), 0.)
        basis = "同一场景 ENU，按实际 submitted 序号及有向航线匹配"
        if a.info["profile_sha256"] != b.info["profile_sha256"]:
            warnings.append("两次提交的控制配置不同")
        if not (a.info["terminal_success"] and b.info["terminal_success"]):
            warnings.append("缺少两侧唯一的任务成功终态证据")
    changed = sorted(k for k in a.frozen.keys() | b.frozen.keys() if a.frozen.get(k) != b.frozen.get(k))
    if changed:
        warnings.append("记录输入版本或配置不一致或缺失 · " + ", ".join(changed))
    if a.cuts or b.cuts:
        warnings.append("发现不连续测量段，详见分段编号、留空行及各项覆盖率")
    by_progress = align == "progress"
    span = end_a - start_a if by_progress else max(end_a - start_a, end_b - start_b)
    if duration_s is not None:
        span = min(span, duration_s)
    highest, baseline, rows = {}, {}, []
    previous = None
    for tick in range(math.floor((span + ROUNDING_S) / step_s) + 1):
        offset = min(tick * step_s, span)
        row = _pair(a, b, start_a + offset, start_b + offset, route, by_progress, highest)
        row["elapsed_s"] = offset
        rows.append(row)
        if not row["gap"]:
            ta, tb = row["a_t_s"], row["b_t_s"]
            p = a.sample(ta) if start_a <= ta <= end_a + ROUNDING_S else None
            q = b.sample(tb) if start_b <= tb <= end_b + ROUNDING_S else None
            if not p or not q:
                row["gap"] = "missing_both" if not p and not q else "missing_a" if not p else "missing_b"
        if row["gap"]:
            baseline.clear()
            continue
        segments = p["segment"], q["segment"]
        if segments != previous:
            baseline.clear()
            previous = segments
        a.evidence(ta, p, row, "a_", baseline)
        b.evidence(tb, q, row, "b_", baseline)
        _measure(row, a, b, p, q, b_to_a, route, step_s)
    for trace, start, end in ((a, start_a, end_a), (b, start_b, end_b)):
        anchor = trace.sample(start)
        if not by_progress or trace is a:
            end = min(end, start + span)
        elif duration_s is not None:
            end = max((r["b_t_s"] for r in rows if not r["gap"]), default=start)
        trace.info.update(anchor_s=start, end_s=end, calibration=_calibrations(trace, start, end),
                          anchor_pose=anchor and anchor["pose"], anchor_velocity=anchor and anchor["velocity"])
    matched = sum(not r["gap"] for r in rows)
    if not matched:
        warnings.append("没有同段可配对位置，无法判断")
    summary = {
        "schema": 1, "align": align, "execution": execution if route else None, "basis": basis,
        "a": a.info, "b": b.info, "step_s": step_s, "duration_s": span, "warnings": warnings,
        "b_to_a": {"translation_m": list(b_to_a.xyz), "yaw_rad": b_to_a.yaw},
        "requested": len(rows), "matched": matched, "coverage": matched / len(rows),
        "gaps": dict(Counter(r["gap"] for r in rows if r["gap"])),
        "metrics": {name: _statistics(rows, name) for name in ERRORS},
    }
    if vision is not None:
        summary["vision"] = _vision(vision, a.info, b.info)
        if not summary["vision"]["matched"]:
            warnings.append("本次执行区间没有可配对的曝光，不能比较检测结果")
    return summary, rows


def export(summary, rows, output):
    """Reserve both files before creating a fresh directory. Never replace a source or old result."""
    path = Path(output).expanduser().resolve()
    if not path.is_relative_to(LOCAL.resolve()) or any((p / "manifest.json").exists() for p in path.parents):
        raise ValueError("结果请放在 visual_simulation/local 下、原记录目录之外")
    if path.exists():
        raise FileExistsError("比较结果目录已存在，请使用新目录")
    table = io.StringIO()
    columns = ["elapsed_s", "a_t_s", "b_t_s", "gap", "waypoint", "progress"]
    for prefix in ("a_", "b_"):
        columns.extend(prefix + key for key in ("segment", "lane", "lo_ns", "hi_ns", "lo_source_s", "hi_source_s",
                                                "fraction", "reference_t_s", "ekf_t_s"))
    writer = csv.DictWriter(table, [*columns, *ERRORS])
    writer.writeheader()
    writer.writerows(rows)
    data = table.getvalue().encode()
    report = dict(summary, csv_sha256=hashlib.sha256(data).hexdigest())
    document = (json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n").encode()
    # Include directory and block rounding in addition to the exact encoded lengths.
    with reserve([(path, len(data) + len(document) + 3 * 4096)]):
        path.mkdir(parents=True)
        for name, content in (("pairs.csv", data), ("summary.json", document)):
            with (path / name).open("xb") as stream:
                stream.write(content)


def main(argv=None):
    """Print evidence to stdout or export into an explicitly requested fresh directory."""
    parser = argparse.ArgumentParser(description="离线轨迹对比，差值为 B 转入 A 后减 A")
    parser.add_argument("left", type=Path, help="A 记录目录、BIN 或地面站 JSONL")
    parser.add_argument("right", type=Path, help="B 记录目录、BIN 或地面站 JSONL")
    parser.add_argument("--align", choices=("event", "progress", "anchors"), default="event")
    parser.add_argument("--execution", type=int, default=1, help="按实际提交顺序，从 1 开始")
    for side in ("a", "b"):
        parser.add_argument("--flight-" + side, type=int, default=1, help="BIN 航次，从 1 开始")
    parser.add_argument("--anchors", type=float, nargs=2, metavar=("A_S", "B_S"))
    parser.add_argument("--b-to-a", type=float, nargs=4, metavar=("X_M", "Y_M", "Z_M", "YAW_DEG"))
    parser.add_argument("--basis", default="", help="时间锚点和坐标变换的来源及限制")
    parser.add_argument("--step-s", type=float, default=STEP_S)
    parser.add_argument("--duration-s", type=float, help="从锚点起最多比较的秒数")
    parser.add_argument("--vision", type=Path, nargs=2, metavar=("VIDEO_A", "VIDEO_B"),
                        help="按任务提交后的曝光时间对比两份对应的 P10 检测结果目录")
    parser.add_argument("--out", type=Path, help="新建结果目录，缺省仅输出 JSON")
    opts = vars(parser.parse_args(argv))
    output = opts.pop("out")
    if transform := opts["b_to_a"]:
        opts["b_to_a"] = Alignment(tuple(transform[:3]), math.radians(transform[3]))
    try:
        summary, rows = compare(**opts)
        if output:
            export(summary, rows, output)
        print(json.dumps(summary, ensure_ascii=False, allow_nan=False, indent=2))
    except (OSError, RuntimeError, ValueError, KeyError, TypeError) as exc:
        parser.error(str(exc))
    return 0 if summary["matched"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
