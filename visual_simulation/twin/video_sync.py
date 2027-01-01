"""Exposure-to-pose synchronization. Only paired events establish a clock transform.
All epoch values remain integer nanoseconds. Never infer exposure from delivery.
"""

from bisect import bisect_left
from math import sqrt
from operator import itemgetter

import numpy as np

from ground_station_core.qt_ui.twin_telemetry import blend_pose

from .replay import _connected, _valid

STEP_NS = 20_000_000  # Split a clock fit on an abrupt offset change (20 ms by default).
_STAMP = itemgetter("stamp_ns")


def nanoseconds(value):
    return type(value) is int and value >= 0


def fit_clock(pairs, step_ns=STEP_NS):
    """Fit paired event clocks in acquisition order. A singleton cannot calibrate drift."""
    if not nanoseconds(step_ns) or not step_ns:
        raise ValueError("时钟切段阈值必须为正整数纳秒")
    parts = []
    for i, (x, y) in enumerate(pairs):
        if not (nanoseconds(x) and nanoseconds(y)):
            raise ValueError("校时事件需要两个整数纳秒时间戳")
        cause = "start" if not i else ""
        if i:
            a, b = parts[-1]["pairs"][-1]
            if x <= a or y <= b:
                cause = "rollback"
            elif abs((x - a) - (y - b)) > step_ns:
                cause = "step"
        if cause:
            parts.append({"segment": len(parts), "cause": cause, "first": i, "pairs": []})
        parts[-1]["pairs"].append((x, y))
    for part in parts:
        rows = part.pop("pairs")
        x0, y0 = rows[0]
        part.update(start_ns=x0, end_ns=rows[-1][0], count=len(rows), drift_ppm=None)
        if len(rows) < 2:
            continue
        # Fit the small offset change, never a float-valued Unix timestamp.
        dx = np.array([x - x0 for x, _ in rows], dtype=float)
        dy = np.array([(y - y0) - (x - x0) for x, y in rows], dtype=float)
        centered = dx - dx.mean()
        drift = float((centered @ dy) / (centered @ centered))
        offset = round(float(dy.mean() - drift * dx.mean()))
        part.update(offset_ns=y0 - x0 + offset, drift_ppm=drift * 1e6)
        errors = [y - convert_clock(part, x) for x, y in rows]
        part.update(rms_ns=sqrt(sum(r*r for r in errors) / len(errors)), max_ns=max(map(abs, errors)),
                    residuals_ns=errors)
    return parts


def convert_clock(part, exposure_ns):
    """Map only within a bracketed, identified clock segment. No extrapolation."""
    if part["drift_ppm"] is None or not part["start_ns"] <= exposure_ns <= part["end_ns"]:
        return None
    correction = round((exposure_ns - part["start_ns"]) * part["drift_ppm"] * 1e-6)
    return exposure_ns + part["offset_ns"] + correction


class PoseTrack:
    """Bisect only within monotone runs. Preserve bad samples as interpolation barriers."""

    def __init__(self, rows):
        self.runs = []
        self.continuous = []
        split = True
        epoch = 0
        for row in rows:
            stamp = row.get("stamp_ns")
            if not nanoseconds(stamp):
                split = True
                continue
            if split or stamp <= self.runs[-1][-1]["stamp_ns"]:
                if self.runs:
                    epoch += 1
                self.runs.append([])
                self.continuous.append([])
            group = self.runs[-1]
            if "t" not in row:
                origin = group[0]["stamp_ns"] if group else stamp
                row = dict(row, t=(stamp - origin) / 1e9)
            keys = ("segment", "clock_segment", "session_id", "frame_id", "map_id", "origin_id")
            if group and (not _connected(group[-1], row) or any(group[-1].get(k) != row.get(k) for k in keys)):
                epoch += 1
            group.append(row)
            self.continuous[-1].append(epoch)
            split = False

    def query(self, stamp, run=None):
        """Return both measured endpoints. Never search past a failed or missing sample."""
        candidates = [(i, g) for i, g in enumerate(self.runs) if (run is None or run == i)
                      and _STAMP(g[0]) <= stamp <= _STAMP(g[-1])]
        if len(candidates) != 1:
            return {"reason": "ambiguous_pose_clock" if candidates else "no_bracket"}
        i, group = candidates[0]
        index = bisect_left(group, stamp, key=_STAMP)
        b = group[index]
        a = b if _STAMP(b) == stamp else group[index - 1]
        epochs = self.continuous[i]
        result = {"pose_run": i, "pose_epoch": epochs[index], "before": a, "after": b}
        if a is b:
            if not _valid(a):
                return dict(result, reason="invalid_pose")
            fraction = 0.
        else:
            if epochs[index - 1] != epochs[index]:
                return dict(result, reason="pose_break")
            fraction = (stamp - _STAMP(a)) / (_STAMP(b) - _STAMP(a))
        nearest = _STAMP(a if fraction <= .5 else b) - stamp
        return dict(result, pose=blend_pose(a["pose"], b["pose"], fraction),
                    fraction=fraction, pose_delta_ns=nearest)


def synchronize(frames, poses, *, same_clock=False, fits=()):
    """Join a single camera and flight in exposure order, rejecting unidentified resets."""
    track = PoseTrack(poses)
    previous = {}
    broken = set()
    for row in frames:
        stamp = row.get("exposure_ns")
        segment = row.get("clock_segment", 0 if len(fits) <= 1 else None)
        if not nanoseconds(stamp):
            yield {"reason": "missing_exposure"}
            continue
        if not nanoseconds(segment):
            yield {"reason": "missing_clock_segment"}
            continue
        if stamp <= previous.get(segment, -1):
            broken.add(segment)
        previous[segment] = stamp
        if segment in broken:
            yield {"reason": "exposure_rollback"}
            continue
        if same_clock:
            query = stamp
        elif segment < len(fits):
            query = convert_clock(fits[segment], stamp)
        else:
            yield {"reason": "missing_clock_fit"}
            continue
        if query is None:
            yield {"reason": "outside_clock_fit"}
            continue
        match = track.query(query, row.get("pose_run"))
        # A delayed receipt can be written after a host clock step, even on one machine.
        if same_clock and match.get("before", {}).get("clock_segment", segment) != segment:
            match = {"reason": "clock_segment_mismatch"}
        yield dict(match, query_ns=query, clock_segment=segment, clock_offset_ns=query - stamp)
