"""Shared offline and workbench measurements with explicit gaps and directed legs."""

from __future__ import annotations

import csv
import itertools
import json
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict
from math import degrees, hypot
from pathlib import Path

import numpy as np

from .coordinates import wrap
from .extensions import cross_track
from .recording import TIME, write_json
from .replay import station_executions

TRACKS = ("truth", "raw", "extnav", "ekf", "reference")
# The deployment matcher admits 20 ms on either side. Do not bridge larger holes.
MAX_ALIGNMENT_S = 0.020


def truth_xy(recording, t):
    """World XY at a sample time, with exactly the same bracketing policy as _errors."""
    rows = recording.streams.get("truth", [])
    i = bisect_left(rows, t, key=TIME)
    if i == len(rows):
        return None
    if rows[i]["t"] == t:
        return rows[i]["pose"][:2]
    if not i or max(t - rows[i - 1]["t"], rows[i]["t"] - t) > MAX_ALIGNMENT_S:
        return None
    a, b = rows[i - 1], rows[i]
    ratio = (t - a["t"]) / (b["t"] - a["t"])
    return [x + ratio * (y - x) for x, y in zip(a["pose"][:2], b["pose"][:2])]


def _legs(r):
    """Index first progress crossings within each submitted route, in execution order."""
    rows = r.streams.get("reference", [])
    events = r.streams.get("events", [])
    executions = r.manifest.get("executions", [])
    size = len(rows), len(events), len(executions)
    cache = getattr(r, "_legs", None)
    if cache is not None and cache[0] == size:
        return cache[1]
    scene = r.manifest["scene"]["waypoints"]
    sent = [e for e in events if e["stage"] == "submitted"]
    starts = [e["t"] for e in sent]
    routes = [e.get("points", []) for e in sent]
    if executions:
        # ground_station may edit the next route after landing. Missing submission times
        # leave the execution ordinal ambiguous, even if the coordinates agree.
        try:
            routes = [e["points"] for e in station_executions(r.manifest, sent)]
        except ValueError:
            return [], [], {}
    elif not sent:
        starts, routes = [float("-inf")], [scene]  # Samples and legacy single flights.
    elif r.manifest.get("experiment", {}).get("baseline_hold_s"):
        # The segmented baseline submits the first point separately. The
        # subsequent reference retains full-route indices via leg_offset.
        starts[0] = float("-inf")
        routes[0] = [*scene[:1], *routes[0]]
    index = defaultdict(list)
    for row in rows:
        leg, progress = row.get("waypoint"), row.get("progress")
        if leg is None or leg < 0 or progress is None:
            continue
        execution = bisect_right(starts, row["t"]) - 1
        if execution < 0:
            continue
        entries = index[execution, leg]
        if not entries or progress > entries[-1][0]:
            entries.append((progress, row["t"]))
    r._legs = size, (starts, routes, index)
    return r._legs[1]


def aligned_time(source, other, t, by_progress=False):
    """Match elapsed time or progress on the very same ordered leg; no extrapolation."""
    if not by_progress:
        frames = other.streams.get(other.pose_stream, []) or other.streams.get("frames", [])
        return t if frames and frames[0]["t"] <= t <= frames[-1]["t"] else None
    a = source.at("reference", t)
    if not a or a.get("progress") is None:
        return None
    starts, source_routes, _ = _legs(source)
    _, other_routes, index = _legs(other)
    execution = bisect_right(starts, t) - 1
    if execution < 0 or execution >= len(other_routes) or a["t"] < starts[execution]:
        return None
    leg = a["waypoint"]
    # Tickets are local to one run. Compare the same ordinal and both
    # directed endpoints of the actual routes, even for repeated flights.
    routes = source_routes[execution], other_routes[execution]
    if not 0 <= leg < min(map(len, routes)):
        return None
    for i in range(max(0, leg - 1), leg + 1):
        if any(abs(routes[0][i][k] - routes[1][i][k]) > 1e-6 for k in ("x", "y", "z")):
            return None
    rows = index.get((execution, leg), [])
    p = a["progress"]
    if not rows or p < rows[0][0] or p > rows[-1][0]:
        return None
    i = bisect_left(rows, (p,))
    if rows[i][0] == p:
        return rows[i][1]
    lo, hi = rows[i - 1], rows[i]
    return lo[1] + (p - lo[0]) * (hi[1] - lo[1]) / (hi[0] - lo[0])


def _trajectory(rows, *, observations=False):
    """Expand one numeric track without allocating intermediate Python pose lists."""
    t = np.fromiter((r["t"] for r in rows), dtype=float, count=len(rows))
    missing = [np.nan] * 6
    poses = (r["pose"] if not observations or r.get("valid", True) else missing for r in rows)
    return t, np.fromiter(poses, dtype=(float, 6), count=len(rows))


def _error_arrays(source, rows, offset):
    """Interpolate bracketing truth poses only. Never smooth measurement jumps."""
    source_time, poses = source
    t, obs = _trajectory(rows, observations=True)
    index = np.searchsorted(source_time, t).clip(0, len(source_time) - 1)
    left = (index - 1).clip(0)
    gap = np.minimum(source_time[index] - t, t - source_time[left])
    valid = (
        (t >= source_time[0])
        & (t <= source_time[-1])
        & ((gap == 0) | (np.maximum(source_time[index] - t, t - source_time[left]) <= MAX_ALIGNMENT_S))
        & np.isfinite(obs).all(axis=1)
    )
    x, y, yaw = (
        np.interp(t, source_time, column) for column in (poses[:, 0], poses[:, 1], np.unwrap(poses[:, 5]))
    )
    dx, dy, angle = obs[:, 0] - x, obs[:, 1] - y, wrap(obs[:, 5] - yaw)
    xy = np.hypot(dx, dy)
    local = np.hypot(dx + offset[0], dy + offset[1])
    return t, xy, angle, local, valid


def _errors(truth, rows, offset):
    """Materialize time series for interactive and sparse report consumers."""
    if not rows or not truth:
        return []
    t, xy, angle, local, valid = _error_arrays(_trajectory(truth), rows, offset)
    return [
        (float(ti), float(e), float(a), float(l)) if ok else (float(ti), None, None, None)
        for ti, e, a, l, ok in zip(t, xy, angle, local, valid)
    ]


def _series_rows(recording):
    """Stream the CSV in curve order, without materializing all time-value pairs."""
    streams = recording.streams
    truth = streams.get("truth", [])
    for i, axis in enumerate("xyz"):
        for row in truth:
            yield f"physical_{axis}", row["t"], row["pose"][i]
    for row in truth:
        yield "speed", row["t"], hypot(*row["velocity"]) if "velocity" in row else None
    source = _trajectory(truth) if truth else None
    for name in TRACKS[1:]:
        rows = streams.get(name)
        if not rows or source is None:
            continue
        offset = recording.manifest["experiment"]["offset"] if name == "raw" else (0.0, 0.0)
        times, xy, yaw, local, valid = _error_arrays(source, rows, offset)
        curves = [(name + "_xy", xy), (name + "_yaw", yaw)]
        if name == "raw":
            curves.append(("local_xy", local))
        for key, values in curves:
            for t, value, ok in zip(times, values, valid):
                yield key, float(t), float(value) if ok else None
    for i, axis in enumerate("xyz"):
        for row in streams.get("reference", []):
            yield f"reference_{axis}", row["t"], row["pose"][i]
    if recording.manifest["mode"] == "flight":
        estimates = streams.get("ekf", [])
        for i, axis in enumerate("xyz"):
            for row in estimates:
                yield f"flight_{axis}", row["t"], row["pose"][i]
        for row in estimates:
            yield "flight_speed", row["t"], hypot(*row["velocity"][:2])
        for i, axis in enumerate(("roll", "pitch", "yaw"), 3):
            for row in estimates:
                yield f"flight_{axis}", row["t"], row["pose"][i]
    for i, axis in enumerate(("x", "y", "yaw")):
        for row in streams.get("correction", []):
            yield f"correction_{axis}", row["t"], row["transform"][i] if row["valid"] else None
    for stream, names in (
        ("control", ("thrust", "roll", "pitch", "yaw")),
        ("frames", ("latency_s", "render_s")),
    ):
        for name in names:
            for row in streams.get(stream, []):
                yield name, row["t"], row.get(name)


def series(recording):
    """Curves use seconds, metres, radians and SI rates. None means no evidence."""
    result = defaultdict(list)
    for name, t, value in _series_rows(recording):
        result[name].append((t, value))
    return dict(result)


def stats(values):
    """Summarize a finite distribution. No data is never reported as zero error."""
    if isinstance(values, np.ndarray) and values.dtype.kind in "fiu":
        a = np.asarray(values, dtype=float)
    else:
        a = np.fromiter((x for x in values if x is not None), dtype=float)
    if not a.size:
        return None
    p95, p99 = np.percentile(a, [95, 99])
    return {
        "samples": len(a),
        "rms": float(np.sqrt(np.mean(a * a))),
        "min": float(a.min()),
        "median": float(np.median(a)),
        "p95": float(p95),
        "p99": float(p99),
        "max": float(a.max()),
    }


def resolution(truth):
    """Empirical cross-stream budget, not a camera accuracy claim or EKF time correction."""
    if len(truth) < 2 or "arrival_ns" not in truth[0]:
        return None
    phase = np.array([abs(r["arrival_ns"] - r["stamp_ns"]) * 1e-9 for r in truth])
    period = np.median(np.diff([r["source_s"] for r in truth]))
    dt = float(np.percentile(phase, 95) + period)
    speed = max(hypot(*r["velocity"][:2]) for r in truth)
    rotation = max(hypot(*r["gyro"]) for r in truth)
    # Six decimal JSON output: <=1 um planar rounding, <=2 urad from four components.
    return {
        "alignment_s": dt,
        "max_horizontal_m_s": speed,
        "max_angular_rad_s": rotation,
        "xy_m": speed * dt + 1e-6,
        "attitude_deg": degrees(rotation * dt + 2e-6),
    }


def _camera(streams):
    frames = streams.get("frames", [])
    dropped = streams.get("drops", [])
    span = frames[-1]["t"] - frames[0]["t"] if frames else 0.0
    camera = {
        "frames": len(frames),
        "dropped": len(dropped) + sum(row.get("missed", 0) for row in [*frames, *dropped]),
        "effective_hz": (len(frames) - 1) / span if span > 0 else None,
        "render_ms": stats(row["render_s"] * 1000 for row in frames),
        "latency_ms": stats(row["latency_s"] * 1000 for row in frames),
        "drop_causes": dict(Counter(row.get("reason", "unknown") for row in dropped)),
        "missed_ticks": sum(row.get("missed", 0) for row in [*frames, *dropped]),
        "queue": stats(row.get("queued") for row in frames),
        "archive_depth": stats(row.get("archive_depth") for row in frames),
        "subscriber_frames": sum(bool(r.get("subscribed")) for r in frames),
        "shared_frames": sum(bool(r.get("shared")) for r in frames),
        "active_latency_ms": stats(r["latency_s"] * 1000 for r in frames
                                   if r.get("subscribed") or r.get("shared")),
        **{
            key + "_ms": stats(row[key + "_s"] * 1000 for row in frames if key + "_s" in row)
            for key in ("image", "jpeg", "write", "annotation", "archive_wait",
                        "render_wait", "publish", "gpu_draw", "gpu_read")
        },
    }
    if any("ue_roundtrip_ms" in row for row in frames):
        # Use delivered downcam timestamps only. UE transport uses its own monotonic clock.
        for key in ("physics_ms", "physics_cpu_ms", "ue_pack_ms", "ue_pack_cpu_ms", "ue_roundtrip_ms"):
            camera[key] = stats(row.get(key) for row in frames)
        for key, begin, end in (("fdm_to_queue_ms", "fdm_arrival_ns", "queued_ns"),
                                ("validation_ms", "received_ns", "validated_ns")):
            camera[key] = stats((row[end] - row[begin]) * 1e-6 for row in frames if begin in row and end in row)
    return camera


def odin_delivery(rows):
    """Separate source age, publish call time and the age on return from ROS."""
    return {
        name: stats((row[end] - row[begin]) * 1e-6 for row in rows
                    if row.get("valid", True) and begin in row and end in row)
        for name, begin, end in (
            ("age_ms", "stamp_ns", "arrival_ns"),
            ("publish_ms", "arrival_ns", "published_ns"),
            ("return_age_ms", "stamp_ns", "published_ns"),
        )
    }


def _control(streams):
    """Use the onboard tracking clock. Preserve intervals across landings separately."""
    rows = streams.get("control", [])
    ticks = [row for row in rows if "monotonic_s" in row]
    statuses = streams.get("status", [])
    landed = [b["t"] for a, b in itertools.pairwise(statuses)
              if a.get("armed") and not b.get("armed") and b.get("on_ground")]
    periods, turns = [], []
    for a, b in itertools.pairwise(ticks):
        dst = turns if any(a["t"] < t <= b["t"] for t in landed) else periods
        dst.append((b["monotonic_s"] - a["monotonic_s"]) * 1000)
    # Reference and feedback are split from the same TrackingSample message.
    seq = [r["seq"] for r in streams.get("reference", []) if "seq" in r]
    return {
        "tracking_interval_ms": stats(periods),
        "controller_period_ms": stats(row["dt_s"] * 1000 for row in rows if "dt_s" in row),
        "deadline_count_last": statuses[-1].get("deadlines") if statuses else None,
        "peak_jitter_ms": max((s["jitter_ms"] for s in statuses if "jitter_ms" in s), default=None),
        "across_landings_ms": stats(turns),
        "sequence_breaks": sum(b != a + 1 for a, b in itertools.pairwise(seq)) if len(seq) > 1 else None,
        "pose_age_ms": stats(row["pose_age_s"] * 1000 for row in rows if "pose_age_s" in row),
        "arrival_ms": stats((row["arrival_ns"] - row["stamp_ns"]) / 1e6 for row in rows
                            if "arrival_ns" in row and "stamp_ns" in row),
    }


def synchronization(recording):
    """Resolve the service's actual match against raw stamps, never a second oracle match."""
    streams = recording.streams
    if not streams.get("matches"):
        return
    frames = {}
    for row in streams.get("frames", []):
        stamp = row.get("stamp_ns")
        if stamp is not None:
            # A duplicated header cannot identify a unique exposure.
            frames[stamp] = row if stamp not in frames else {}
    raw = {
        row["stamp_ns"]
        for row in streams.get("raw", [])
        if row.get("valid", True) and row.get("stamp_ns") is not None
    }
    for match in streams["matches"]:
        stamp = match["image_stamp_ns"]
        frame = frames.get(stamp, {})
        sample = frame.get("sample_ns")
        # The production journal reports an absolute difference. Neither sign
        # can be inferred if both candidates exist or it fell back to arrival.
        delta = round(match["match_ms"] * 1e6)
        candidates = {stamp - delta, stamp + delta} & raw
        selected = candidates.pop() if match["source"] == "header" and len(candidates) == 1 else None
        yield {
            "job": match["job"],
            "frame": frame.get("frame"),
            "t_s": frame.get("t"),
            "sample_ns": sample,
            "image_stamp_ns": stamp,
            "raw_stamp_ns": selected,
            "match_source": match["source"],
            "reported_delta_ms": match["match_ms"],
            "raw_minus_exposure_ms": (selected - sample) * 1e-6 if None not in (selected, sample) else None,
        }


def _timing(rows):
    """Separate physics cadence from reception bursts and record which wall clock was available."""
    if len(rows) < 2 or any("source_s" not in r or "arrival_ns" not in r for r in rows):
        return None
    clock = "monotonic_ns" if all("monotonic_ns" in r for r in rows) else "arrival_ns"
    span = (rows[-1][clock] - rows[0][clock]) / 1e9
    source = np.array([r["source_s"] for r in rows])
    elapsed = float(source[-1] - source[0])
    return {
        "clock": clock,
        "source_s": elapsed,
        "wall_s": span,
        "ratio": elapsed / span if span > 0 else None,
        "source_ms": stats(np.diff(source) * 1000),
        "arrival_ms": stats(np.diff([r[clock] for r in rows]) / 1e6),
    }


def _holds(recording, waypoints):
    """Report physical error during final hold separately from the leg transition and landing."""
    rows = recording.streams.get("truth", [])
    ends = []
    for e in recording.streams.get("events", []):
        if e["stage"] != "command" or not e.get("command"):
            continue
        if e["command"] == "waypoints" and e.get("final"):
            leg = next((w for w in waypoints if w["t"] == e["t"]), None)
            if leg:
                ends.append({"start_s": e["t"], "target": leg["target"][:3]})
        elif ends and "end_s" not in ends[-1]:
            ends[-1]["end_s"] = e["t"]
    for hold in ends:
        start = bisect_left(rows, hold["start_s"], key=TIME)
        stop = bisect_left(rows, hold.get("end_s", float("inf")), key=TIME)
        x, y, z = hold["target"]
        hold["xy_m"] = stats(hypot(r["pose"][0] - x, r["pose"][1] - y) for r in rows[start:stop])
        hold["vertical_m"] = stats(abs(r["pose"][2] - z) for r in rows[start:stop])
    return ends


def _camera_recovery(streams):
    """Use exposure times, not the later detector output, to reject stale samples after recovery."""
    recoveries = []
    for event in streams.get("events", []):
        if event["stage"] != "disturbance_end" or event["detail"] != "camera_stop":
            continue
        end = event["t"]
        samples = [r for r in streams.get("results", []) if r.get("valid") and r["t"] >= end]
        recoveries.append(
            {
                "resumed_s": end,
                "accepted": len(samples),
                "fresh": bool(samples)
                and all(r.get("source_t") is not None and r["source_t"] >= end for r in samples),
            }
        )
    return recoveries


def _timed_holds(rows):
    """Measure the onboard wait flag on the reference clock. Never bridge a missing control tick."""
    intervals = []
    previous = None
    for row in rows:
        contiguous = previous is not None and row["seq"] == previous["seq"] + 1
        active = row["calibration"]
        if active and (not contiguous or not previous["calibration"]):
            intervals.append({"waypoint": row["waypoint"], "start": row["t"] if contiguous else None,
                              "end": None, "duration_s": None})
        elif not active and contiguous and previous["calibration"]:
            interval = intervals[-1]
            interval["end"] = row["t"]
            if interval["start"] is not None:
                interval["duration_s"] = row["t"] - interval["start"]
        previous = row
    return intervals


def _error_stats(recording):
    """Reduce one full-rate track at a time, without building unrelated display curves."""
    result = {name: {"xy_m": None, "yaw_deg": None} for name in (*TRACKS[1:], "local")}
    truth = recording.streams.get("truth")
    if not truth:
        return result
    source = _trajectory(truth)
    for name in TRACKS[1:]:
        rows = recording.streams.get(name)
        if not rows:
            continue
        offset = recording.manifest["experiment"]["offset"] if name == "raw" else (0.0, 0.0)
        _, xy, angle, local, valid = _error_arrays(source, rows, offset)
        yaw = stats(np.abs(np.degrees(angle[valid])))
        result[name] = {"xy_m": stats(xy[valid]), "yaw_deg": yaw}
        if name == "raw":
            result["local"] = {"xy_m": stats(local[valid]), "yaw_deg": yaw}
    return result


def evaluate(recording):
    """Pure recomputation from a stored record, also used by the live workbench."""
    metrics = {
        "schema": 1,
        "mode": recording.manifest["mode"],
        "status": recording.manifest["status"],
        "camera": _camera(recording.streams),
        "errors": _error_stats(recording),
    }
    if recording.manifest["mode"] == "flight":
        metrics["flight"] = recording.manifest["flight"]
    elif "cross_track" in recording.manifest["experiment"]["metrics"]:
        metrics["cross_track"] = cross_track(recording, truth_xy)
    if recording.manifest["mode"] == "sitl":
        from .phases import phases

        options = recording.manifest["experiment"]
        if options.get("video", {}).get("backend") == "none":
            metrics["camera"]["enabled"] = False
        if options.get("timed_calibration"):
            metrics["timed_holds"] = _timed_holds(recording.streams.get("reference", ()))
        if "rig_capture" in recording.manifest:
            metrics["rig_capture"] = recording.manifest["rig_capture"]
        metrics.update(phases(recording))
        metrics["camera_recovery"] = _camera_recovery(recording.streams)
        metrics["timing"] = _timing(recording.streams.get("truth", []))
        metrics["control"] = _control(recording.streams)
        metrics["odin_delivery"] = odin_delivery(recording.streams.get("raw", []))
        metrics["scan_count"] = len(recording.streams.get("scans", []))
        metrics["disturbances"] = [
            event["detail"]
            for event in recording.streams.get("events", [])
            if event["stage"] == "disturbance"
        ]
        metrics["final_holds"] = _holds(recording, metrics["waypoints"])
        statuses = recording.streams.get("status", [])
        if statuses:
            last = statuses[-1]
            metrics["ever_armed"] = any(row["armed"] for row in statuses)
            metrics["landed"] = not last["armed"] and last.get("on_ground")
            if metrics["landed"]:
                physical = recording.at("truth", last["t"], MAX_ALIGNMENT_S)
                metrics["ground_position_m"] = physical["pose"][:3] if physical else None
        world = recording.manifest["scene"].get("world")
        if world and (world.get("boxes") or world.get("cylinder_demo")) and recording.manifest["status"] != "running":
            from .factory.contact import swept_clearance
            from .geometry import recorded_room
            from .scanner import planned_clearance

            if demo := world.get("cylinder_demo"):
                world = dict(world, boxes=recorded_room(demo, recording.streams.get("scans")))
            scene = dict(recording.manifest["scene"], world=world)
            metrics["clearance"] = swept_clearance(scene, recording.streams.get("truth"))
            gap = metrics["clearance"]
            if gap and gap["collision"] and world.get("model") == "factory":
                from .scanner import contact_bounds

                gap["mesh_check"] = contact_bounds(recording.streams["truth"], world, gap,
                                                   recording.manifest.get("assets", {}))
            metrics["planned_clearance"] = planned_clearance(
                recording.streams.get("plans", []), world["boxes"]
            )
        metrics["resolution"] = resolution(recording.streams.get("truth", []))
        samples = list(synchronization(recording))
        distances = [
            abs(s["raw_minus_exposure_ms"]) for s in samples if s["raw_minus_exposure_ms"] is not None
        ]
        metrics["synchronization"] = {
            "journal_samples": len(samples),
            "unresolved": len(samples) - len(distances),
            "reported_delta_ms": stats(s["reported_delta_ms"] for s in samples),
            "exposure_delta_ms": stats(distances),
        }
    return metrics


def _csv(path, columns, rows):
    with path.open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        writer.writerows(rows)


def export(recording, path):
    """Export numeric curves and events without replacing the original recording."""
    target = Path(path)
    target.mkdir(parents=True, exist_ok=True)
    summary = evaluate(recording)
    write_json(target / "metrics.json", summary)
    inventory = recording.path / "media/inventory.json"
    if inventory.is_file():
        write_json(target / "media.json", json.loads(inventory.read_text()))
    if rounds := recording.manifest.get("inspections"):
        deliveries = {}
        for index, item in enumerate(rounds, 1):
            name = f"media/round-{index:02d}"
            inventory = recording.path / name / "inventory.json"
            deliveries[name] = {"summary": item, "files": json.loads(inventory.read_text()) if inventory.is_file() else None}
        write_json(target / "media.json", deliveries)
    if summary.get("waypoints"):
        _csv(target / "waypoints.csv", ["waypoint", "t_s", "true_xy_m", "approach_xy_m"],
             ((r["waypoint"] + 1, r["t"], r.get("truth", {}).get("xy_m"),
               r.get("approach_truth", {}).get("xy_m")) for r in summary["waypoints"]))
    _csv(
        target / "series.csv",
        ["series", "t_s", "value_SI"],
        _series_rows(recording),
    )
    _csv(
        target / "trajectories.csv",
        ["stream", "t_s", "x_m", "y_m", "z_m", "roll_rad", "pitch_rad", "yaw_rad", "valid"],
        (
            (name, row["t"], *row.get("pose", [None] * 6), row.get("valid", True))
            for name in TRACKS
            for row in recording.streams.get(name, [])
        ),
    )
    _csv(
        target / "events.csv",
        ["t_s", "stage", "detail", "data_json"],
        (
            (e["t"], e["stage"], e["detail"], json.dumps(e, ensure_ascii=False))
            for e in recording.streams.get("events", [])
        ),
    )
    samples = list(synchronization(recording))
    if samples:
        _csv(target / "synchronization.csv", samples[0].keys(), (s.values() for s in samples))
    return target
