"""Score powered aisle crossings from one continuous SITL truth stream.

Footprint union, uninterrupted boundary-to-boundary passes and a successful
transfer have separate ledgers. Only the latter two require witness times.
"""

from __future__ import annotations

import math
from itertools import pairwise

import numpy as np

from .coordinates import quaternion
from .factory.contact import swept_clearance
from .metrics import MAX_ALIGNMENT_S
from .visibility import intervals


class _Samples:
    """Replay a compact trajectory through the scanner without a million persistent dicts."""

    def __init__(self, samples):
        self.samples = samples

    def __len__(self):
        return len(self.samples)

    def __iter__(self):
        for row in self.samples:
            yield {"t": row[0], "pose": row[1:]}


def samples(rows):
    """Keep times in recorded order. Sorting here would conceal a clock reset."""
    data = (
        rows
        if isinstance(rows, np.ndarray)
        else np.fromiter(((row["t"], *row["pose"]) for row in rows), dtype=(np.float64, 7))
    )
    if data.ndim != 2 or data.shape[1] != 7 or not np.isfinite(data).all():
        raise ValueError("轨迹需要有限的时间和六维姿态")
    if len(data) and np.any(np.diff(data[:, 0]) <= 0):
        raise ValueError("真值时间重复或回退，拒绝拼接航次")
    return data


def _gate(data, lane, valid, inside, outside):
    """Interpolate one observed crossing of X, never one through the side of a rack."""
    if not 0 <= outside < len(data) or not valid[min(inside, outside)]:
        return None
    a, b = data[inside], data[outside]
    if b[1] < lane["start_x_m"]:
        end, x = "west", lane["start_x_m"]
    elif b[1] > lane["end_x_m"]:
        end, x = "east", lane["end_x_m"]
    else:
        return None
    u = (x - a[1]) / (b[1] - a[1])
    if abs(a[2] + (b[2] - a[2]) * u - lane["center_y_m"]) >= lane["width_m"] / 2:
        return None
    return {"end": end, "x": x, "t": float(a[0] + (b[0] - a[0]) * u)}


def _visits(data, lane, valid, adopted, photos):
    """Only contiguous interior samples with witnesses on opposite ends form a pass."""
    start, end = lane["start_x_m"], lane["end_x_m"]
    x = data[:, 1]
    inside = (x >= start) & (x <= end) & (abs(data[:, 2] - lane["center_y_m"]) < lane["width_m"] / 2)
    linked = inside[:-1] & inside[1:] & valid
    first = np.flatnonzero(inside & ~np.r_[False, linked])
    last = np.flatnonzero(inside & ~np.r_[linked, False])
    segments, visits = [], []
    for i, j in zip(first, last, strict=True):
        entry = _gate(data, lane, valid, i, i - 1)
        exit_ = _gate(data, lane, valid, j, j + 1)
        left, right = x[i : j + 1].min(), x[i : j + 1].max()
        for gate in (entry, exit_):
            if gate:
                left, right = min(left, gate["x"]), max(right, gate["x"])
        segments.append((left, right))
        complete = bool(entry and exit_ and entry["end"] != exit_["end"])
        direction = (1 if entry["end"] == "west" else -1) if complete else 0
        t0 = entry["t"] if entry else float(data[i, 0])
        t1 = exit_["t"] if exit_ else float(data[j, 0])
        observed = [row for row in adopted if t0 <= row["source_t"] <= row["t"] <= t1]
        first_line = min(observed, key=lambda r: r["t"], default=None)
        shots = [p for p in photos if p["valid"] and p["aisle_id"] == lane["aisle_id"] and t0 <= p["t"] <= t1]
        cross = data[i : j + 1, 2] - lane["center_y_m"]
        visits.append(
            {
                "aisle_id": lane["aisle_id"],
                "start_t": t0,
                "end_t": t1,
                "entry": entry,
                "exit": exit_,
                "complete": complete,
                "direction": direction,
                "point_indices": [p["index"] for p in shots],
                "inspected_levels": sorted({p["level"] for p in shots}),
                "line_observed": len(observed),
                "recovered_t": first_line["t"] if first_line else None,
                "first_line": first_line,
                "mean_left_of_travel_m": float(cross.mean()) * direction if complete else None,
                "rms_cross_track_m": float(np.sqrt(np.mean(cross * cross))),
                "max_cross_track_m": float(np.max(abs(cross))),
            }
        )
    passes = [v for v in visits if v["complete"]]
    return dict(
        lane,
        complete=bool(passes),
        passes=passes,
        partial_visits=[v for v in visits if not v["complete"]],
        **intervals(segments, start, end),
    ), visits


def _adopted(plan, line):
    """Require an actually adopted observation, never extension or straight fallback."""
    by_index = {w["index"]: w.get("aisle_id") for w in plan["waypoints"]}
    result = {a["aisle_id"]: [] for a in plan["aisles"]}
    for row in line:
        lane = by_index.get(row.get("segment"))
        if row["event"] != "observed" or lane not in result:
            continue
        t = row["t"]
        source = row.get("source_t", t)
        if "source_t" not in row and row.get("frame_ns") and row.get("time_ns"):
            source = t - (row["time_ns"] - row["frame_ns"]) * 1e-9
        result[lane].append(dict(row, source_t=source))
    return result


def _at(data, i, t):
    """Insert the actual interface crossing, preserving wrapped roll, pitch and yaw."""
    a, b = data[i - 1 : i + 1]
    delta = b - a
    delta[4:] = np.arctan2(np.sin(delta[4:]), np.cos(delta[4:]))
    return a + (t - a[0]) / delta[0] * delta


def _needs_review(result):
    """A conservative envelope overlap is inconclusive until checked against actual geometry."""
    return bool(
        result
        and (
            (result.get("plant_travel") or {}).get("collision")
            or not result.get("airframe_04", {}).get("separated", True)
        )
    )


def _transfer(scene, link, data, valid, visits, photos):
    """Join consecutive, different aisles to a continuous transverse passage and resumed work."""
    item = dict(
        link,
        start_t=None,
        end_t=None,
        recovered_t=None,
        inspection_t=None,
        clearance=None,
        complete=False,
        errors=[],
    )
    for i, (prev, nxt) in enumerate(pairwise(visits)):
        if (prev["aisle_id"], nxt["aisle_id"]) != (link["from_aisle"], link["to_aisle"]):
            continue
        if not prev["complete"] or not nxt["complete"]:
            continue
        if prev["exit"]["end"] != link["end"] or nxt["entry"]["end"] != link["end"]:
            continue
        start, end = prev["end_t"], nxt["start_t"]
        item.update(start_t=start, end_t=end)
        lo, hi = np.searchsorted(data[:, 0], [start, end])
        if hi <= lo or not valid[max(lo - 1, 0) : hi].all():
            item["errors"].append("联络道轨迹中断")
            return item
        crossing = np.vstack((_at(data, lo, start), data[lo:hi], _at(data, hi, end)))
        x = prev["exit"]["x"]
        if (crossing[1:-1, 1] > x if link["end"] == "west" else crossing[1:-1, 1] < x).any():
            item["errors"].append("未沿架端外的连续联络道横移")
        clearance = swept_clearance(scene, _Samples(crossing))
        item["clearance"] = clearance
        if not clearance or clearance["collision"]:
            item["errors"].append("联络道净空未通过")
        elif _needs_review(clearance):
            item["errors"].append("联络道保守包络未分离，需复核实态几何")
        # No intervening visit is allowed. At the new end, both an adopted line
        # and a subsequent verified inspection must precede the next transfer.
        for visit in visits[i + 1 :]:
            if visit["aisle_id"] != link["to_aisle"]:
                break
            if item["recovered_t"] is None:
                item["recovered_t"] = visit["recovered_t"]
                item["first_line"] = visit["first_line"]
            if item["recovered_t"] is not None:
                times = [
                    p["t"]
                    for p in photos
                    if p["valid"]
                    and p["aisle_id"] == link["to_aisle"]
                    and max(item["recovered_t"], visit["start_t"]) <= p["t"] <= visit["end_t"]
                ]
                if times:
                    item.update(inspection_t=min(times), recovery_s=item["recovered_t"] - end)
                    break
        if item["recovered_t"] is None:
            item["errors"].append("目标廊内没有重获并采用实测线")
        if item["inspection_t"] is None:
            item["errors"].append("重获后缺少有效检查点")
        item["complete"] = not item["errors"]
        return item
    item["errors"].append("未见相邻贯穿、按计划出界和换廊入界")
    return item


def trajectory(scene, data, photos=(), line=()):
    """Measure length, swept clearance and transfers on all original samples, including turns."""
    plan = scene["inspection_plan"]
    dt = np.diff(data[:, 0])
    distance = np.linalg.norm(np.diff(data[:, 1:4], axis=0), axis=1)
    # Match Reference::observe_raw discontinuity checks and the existing
    # offline matcher. Use quaternions only when the Euler upper bound is large.
    valid = (dt <= 2 * MAX_ALIGNMENT_S) & (distance <= 0.12 + 3 * dt)
    limit = 0.30 + 4 * dt
    for i in np.flatnonzero(abs(np.diff(data[:, 4:], axis=0)).sum(axis=1) > limit):
        a, b = quaternion(*data[i, 4:]), quaternion(*data[i + 1, 4:])
        valid[i] &= abs(np.dot(a, b)) >= math.cos(limit[i] / 2)
    gaps = np.flatnonzero(~valid)
    errors, lanes, visits = [], [], []
    if len(gaps) or not len(dt):
        errors.append("真值中断或位置跳变，未计入缺口航程")
    adopted = _adopted(plan, line)
    for lane in plan["aisles"]:
        result, observed = _visits(data, lane, valid, adopted[lane["aisle_id"]], photos)
        lanes.append(result)
        visits.extend(observed)
        if not result["complete"]:
            errors.append(f"{lane['aisle_id']} 未连续通过两个端面")
        elif not any(v["line_observed"] for v in result["passes"]):
            errors.append(f"{lane['aisle_id']} 未见贯穿期间采用实测线")
    visits.sort(key=lambda visit: visit["start_t"])
    links = [_transfer(scene, link, data, valid, visits, photos) for link in plan["transitions"]]
    for link in links:
        errors.extend(f"{link['id']} {reason}" for reason in link["errors"])
    clearance = swept_clearance(scene, _Samples(data)) if len(data) else None
    if not clearance or clearance["collision"]:
        errors.append("整条航线五球扫掠未通过")
    elif _needs_review(clearance):
        errors.append("植株或 04 保守包络未分离，需复核实态几何")
    pad = plan["pad"]
    home = [pad["x"], pad["y"]]
    at_end = math.dist(home, data[-1, 1:3]) if len(data) else None
    if at_end is None or at_end > pad["radius_m"]:
        errors.append("末位置未返回指定起降区")
    return {
        "aisles": lanes,
        "aisles_complete": sum(a["complete"] for a in lanes),
        "transitions": links,
        "valid_transitions": sum(t["complete"] for t in links),
        "planned_length_m": plan["planned_length_m"],
        "covered_length_m": sum(a["covered_length_m"] for a in lanes),
        "distance_m": float(distance[valid].sum()),
        "clearance": clearance,
        "samples": len(data),
        "needs_exact_review": _needs_review(clearance),
        "trajectory_gaps": [
            {"start_t": float(data[i, 0]), "end_t": float(data[i + 1, 0]), "distance_m": float(distance[i])}
            for i in gaps
        ],
        "pad_error_m": at_end,
        "errors": errors,
    }
