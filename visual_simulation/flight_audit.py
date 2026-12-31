"""Offline SITL evidence for legacy and multi-aisle inspections.

Keep FDM, controller, camera, calibration and DataFlash clocks distinct.
Only files beneath the selected record are read. No ROS or media replay.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from bisect import bisect_left
from collections import defaultdict
from copy import deepcopy
from itertools import pairwise
from pathlib import Path

import numpy as np

from .comparison import _fingerprint
from .fidelity import describe
from .flight import read_flights
from .line.collect import reacquisitions
from .metrics import MAX_ALIGNMENT_S, _camera, _error_arrays, _trajectory, stats
from .metrics import _control as controller_stats
from .phases import _pose_error, _range
from .recording import TIME, Recording, write_json
from .report import _landing, _prechecks
from .review_inputs import current, review_streams
from .shared import _rechecks


def _identity(manifest, events):
    """Identify effective inputs by content and preserve build identifiers separately."""
    scene = deepcopy(manifest["scene"])
    world = scene.get("world", {})
    assets = manifest.get("assets", {})
    if world.get("asset") in assets:
        world["asset"] = assets[world["asset"]]
    options = dict(manifest["experiment"])
    if not options.get("camera_rig"):
        # The legacy pipeline acquired these optional defaults after the baseline.
        for key in ("camera_rig", "sensors", "rig_retention"):
            options.pop(key, None)
    stack, preflight = manifest.get("stack", {}), manifest.get("preflight", {})
    fingerprint = _fingerprint(dict(manifest, scene=scene, experiment=options))
    parts = {
        "scenario": fingerprint, "asset_hashes": sorted(assets.values()),
        "vehicle": {k: v for k, v in stack.items() if k.endswith("_sha256")},
        "sensor": manifest.get("image_camera"),
        "onboard": {k: preflight.get(k) for k in ("onboard", "parameters", "offset", "installation_rad")},
        "device": manifest.get("egl_device") or manifest.get("ue_device"),
        # A ground_station operator can submit different coordinates on the same frozen map.
        "executions": [
            {"points": e.get("points"), "profile": e.get("profile"), "photo_nos": e.get("photo_nos"),
             "tag_search": e.get("tag_search", False),
             "manual": {k: e.get("request", {}).get(k) for k in ("tags", "profile", "search", "photo_nos")}}
            for e in events if e["stage"] == "submitted"
        ],
    }
    return {
        "started_ns": manifest["started_ns"], "seed": manifest["seed"], "scene": scene.get("name"),
        "backend": options["video"]["backend"], "code": manifest.get("code"), "stack": stack,
        "inputs": {k: hashlib.sha256(json.dumps(v, sort_keys=True).encode()).hexdigest()
                   for k, v in parts.items()},
    }


def _distribution(values, times):
    """Attach the position on the recording clock to a distribution's worst sample."""
    summary = stats(values)
    if summary:
        summary["max_t_s"] = float(times[int(np.argmax(values))])
    return summary


def _matches(source, query):
    """Use only unique identities. A duplicate stamp on either stream is ambiguous."""
    if not len(source) or not len(query):
        empty = np.empty(0, dtype=int)
        return empty, empty
    order = np.argsort(source, kind="stable")
    stamps = source[order]
    lo, hi = np.searchsorted(stamps, query), np.searchsorted(stamps, query, side="right")
    _, first, counts = np.unique(query, return_index=True, return_counts=True)
    indices = np.sort(first[counts == 1])
    indices = indices[(hi - lo)[indices] == 1]
    return order[lo[indices]], indices


def _chain(record):
    """Signed ROS receipt differences on one host, pairing the measured original stamp."""
    base = record.manifest["started_ns"]
    report, clocks = {}, {}
    for name in ("raw", "corrected", "extnav"):
        rows = record.streams[name]
        valid = ((r["stamp_ns"], r["arrival_ns"]) for r in rows
                 if r.get("valid", True) and "stamp_ns" in r and "arrival_ns" in r)
        stamps = clocks[name] = np.fromiter(valid, dtype=(np.int64, 2))
        t = (stamps[:, 0] - base) * 1e-9
        received = np.sort(stamps[:, 1])
        report[name] = {
            "rows": len(rows), "timed": len(stamps),
            "age_ms": _distribution((stamps[:, 1] - stamps[:, 0]) * 1e-6, t),
            "source_interval_ms": _distribution(np.diff(stamps[:, 0]) * 1e-6, t[1:]),
            "arrival_order_reversed": int(np.count_nonzero(np.diff(stamps[:, 1]) < 0)),
            "arrival_interval_ms": _distribution(np.diff(received) * 1e-6, (received[1:] - base) * 1e-9),
        }
    for a, b in pairwise(clocks):
        before, after = clocks[a], clocks[b]
        i, j = _matches(before[:, 0], after[:, 0])
        difference = after[j, 1] - before[i, 1]
        report[f"{a}_to_{b}"] = {
            "matched": len(i), "unresolved": len(after) - len(j),
            "receipt_order_reversed": int(np.count_nonzero(difference < 0)),
            "observer_delta_ms": _distribution(difference * 1e-6, (after[j, 0] - base) * 1e-9),
        }
    for stage in report.values():
        for item in stage.values():
            if isinstance(item, dict) and "max_t_s" in item:
                truth = record.at("truth", item["max_t_s"], MAX_ALIGNMENT_S)
                item["max_position_m"] = truth["pose"][:3] if truth else None
    return report


def _dataflash(record):
    """Reuse the P7 primary-lane motion and VISP method, strictly within each ARM interval."""
    truth, external = record.streams["truth"], record.streams["extnav"]
    flights, errors = [], []
    # Match the unsigned wire clock on both sides. Mixed int64/uint64 comparisons lose precision.
    sources = np.fromiter((r["stamp_ns"] // 1000 for r in truth), dtype=np.uint64)
    sent = np.fromiter((r["stamp_ns"] // 1000 for r in external), dtype=np.uint64)
    for path in sorted((record.path / "sitl/logs").glob("*.BIN")):
        try:
            if not path.resolve().is_relative_to(record.path):
                raise ValueError("BIN 路径超出本次记录")
            for number, flight in enumerate(read_flights(path), 1):
                if not flight.end_us or len(flight.ekf) < 2:
                    errors.append(f"{path.name} #{number} 缺少停桨或主 EKF 记录")
                    continue
                result = describe(flight)
                # Same microsecond pairing as sitl.study._vision. Never subtract
                # wall-clock RTimeUS directly from FCU-local TimeUS.
                vision = [v for v in flight.extnav if v["valid"] and v.get("remote_us")]
                remote = np.fromiter((v["remote_us"] for v in vision), dtype=np.uint64)
                i, j = _matches(sent, remote)
                k, p = _matches(sources, remote[j])
                delays, distances, times = [], [], []
                for input_index, local_index in zip(k, p, strict=True):
                    source = truth[input_index]
                    actual = vision[j[local_index]]
                    pose = external[i[local_index]]["pose"]
                    delays.append(actual["source_us"] * 1e-3 - source["source_s"] * 1e3)
                    distances.append(math.dist(actual["pose"][:3], pose[:3]))
                    times.append(source["t"])
                result.update(file=path.name, flight=number, visp_matched=len(k), visp_rows=len(flight.extnav),
                              visp_minus_fdm_ms=_distribution(delays, times),
                              visp_extnav_xyz_m=_distribution(distances, times))
                flights.append(result)
        except (ValueError, OSError, RuntimeError, AttributeError) as exc:
            errors.append(f"{path.name} · {exc}")
    return {"flights": flights, "errors": errors or ([] if flights else ["缺少本次飞行 BIN"])}


def _control(record):
    """Locate the largest measured controller cycle, keeping simultaneous camera costs separate."""
    rows = record.streams["control"]
    ticks = np.fromiter(((r["t"], r["dt_s"]) for r in rows if "dt_s" in r), dtype=(float, 2))
    out = controller_stats(record.streams)
    if not len(ticks):
        return out
    out["controller_period_ms"] = _distribution(ticks[:, 1] * 1000, ticks[:, 0])
    t, duration = ticks[ticks[:, 1].argmax()]
    point = record.at("truth", t, MAX_ALIGNMENT_S)
    state = record.at("status", t)
    ref = record.at("reference", t, MAX_ALIGNMENT_S)
    base = record.manifest["started_ns"]
    concurrent = []
    for frame in record.streams["frames"]:
        start = frame.get("queued_ns", frame.get("sample_ns"))
        end = frame.get("received_ns", frame.get("arrival_ns"))
        if start and end and (start - base) * 1e-9 <= t and (end - base) * 1e-9 >= t - duration:
            concurrent.append({k: frame[k] for k in ("frame", "t", "queued", "latency_s", "render_s") if k in frame})
    out["worst_cycle"] = {
        "t": float(t), "position_m": point["pose"][:3] if point else None,
        "mode": state.get("mode") if state else None, "downcam_overlap": concurrent,
        "waypoint_index": ref["waypoint"] + 1 if ref and ref.get("waypoint", -1) >= 0 else None,
    }
    return out


def _handover(record, at):
    """Only compare adjacent controller ticks and their same-message references."""
    rows = record.streams["control"]
    index = bisect_left(rows, at, key=TIME)
    if not 0 < index < len(rows):
        return None
    a, b = rows[index - 1:index + 1]
    x, y = (record.at("reference", row["t"], 0.0) for row in (a, b))
    if (not x or not y or "seq" not in x or y.get("seq") != x["seq"] + 1 or
            x["stamp_ns"] != a["stamp_ns"] or y["stamp_ns"] != b["stamp_ns"]):
        return None
    return {
        "interval_ms": (b["t"] - a["t"]) * 1000,
        "reference_mm": math.dist(x["pose"][:3], y["pose"][:3]) * 1000,
        "dob_delta": math.dist(a["dob"], b["dob"]) if "dob" in a and "dob" in b else None,
    }


def _readers(record):
    """Reconcile actual use of each down image, including concurrent shared readers."""
    streams, manifest = record.streams, record.manifest
    shared = bool(manifest["experiment"].get("shared_camera"))
    frames = {}
    by_stamp = {}
    for row in streams["frames"]:
        key = row.get("frame"), row.get("stamp_ns")
        frames[key] = row if key not in frames else None
        by_stamp[key[1]] = row if key[1] not in by_stamp else None
    selected = defaultdict(set)
    observations = {"line_image": [], "precheck": [], "results": streams["results"]}
    adopted = []
    # Detector input traces are appended after shutdown, in a different file
    # order from their capture times. Retain only cross-check identities.
    for row in review_streams(record.path, ("line_image", "precheck", "line")):
        name = row["stream"]
        if name == "line":
            if row["event"] == "observed":
                frame = by_stamp.get(row["frame_ns"])
                adopted.append({"t": row["t"], "revision": row.get("revision"),
                                "segment": row.get("segment"), "session": row.get("session"),
                                "source_t": frame["t"] if frame else None,
                                "frame": frame["frame"] if frame else None})
        elif name == "line_image":
            observations[name].append({"frame": row["frame"], "stamp_ns": row["stamp_ns"],
                                       "metrics": {k: row.get("metrics", {}).get(k) for k in ("sequence", "mono_ns")}})
        else:
            observations[name].append(row)
    adopted.sort(key=TIME)
    result = {"shared": shared, "frames": len(streams["frames"]),
              "duplicate_frame_ids": len(streams["frames"]) - len({k[0] for k in frames}),
              "duplicate_stamps": len(streams["frames"]) - len(by_stamp),
              "offered": manifest.get("shared_downcam", {}).get("offered"),
              "subscribed_frames": sum(bool(r.get("subscribed")) for r in streams["frames"]),
              "shared_frames": sum(bool(r.get("shared")) for r in streams["frames"])}
    for name, rows in observations.items():
        missing = duplicate = errors = wrong_clock = 0
        for row in rows:
            if row.get("error"):
                errors += 1
                continue
            key = row.get("frame"), row.get("stamp_ns")
            frame = frames.get(key)
            if not frame:
                missing += 1
                continue
            duplicate += int(key in selected[name])
            selected[name].add(key)
            if shared:
                meta = row.get("quality", row.get("metrics", {}))
                if (not frame.get("shared") or "mono_ns" not in frame or (name != "precheck" and
                        (meta.get("sequence"), meta.get("mono_ns")) != (key[0], frame["mono_ns"]))):
                    wrong_clock += 1
        result[name] = {"observed": len(rows), "linked": len(selected[name]), "duplicates": duplicate,
                        "missing": missing, "errors": errors, "wrong_clock": wrong_clock}
    tags = {key: {"tags": r.get("annotations", {}).get("tags", []), "t": r["t"], "path": r.get("path", "")}
            for key in selected["precheck"] if (r := frames[key])}
    precheck = sorted(observations["precheck"], key=TIME)
    result.update(
        precheck_phases=list(_prechecks(precheck, tags)),
        rechecks=list(_rechecks({"events": streams["events"], "precheck": precheck})),
        line_precheck_overlap=len(selected["line_image"] & selected["precheck"]),
        line_sample_overlap=len(selected["line_image"] & selected["results"]),
        adopted=len(adopted), adopted_without_frame=sum(r["source_t"] is None for r in adopted),
        subscription_events=[{k: r[k] for k in ("stage", "t", "detail", "action", "job") if k in r}
                             for r in streams["events"] if r["stage"] in (
                             "line_open", "line_release_requested", "line_released", "line_close", "camera")],
    )
    return result, adopted


def _calibrations(record, summary, adopted):
    """Associate real calibration jobs and recovery events without guessing missing handovers."""
    jobs = summary.get("jobs", [])
    events = record.streams["events"]
    for index, job in enumerate(jobs):
        times = job["times"]
        start, active = times["start"], times.get("active")
        prior = jobs[index - 1]["times"]["start"] if index else -math.inf
        stop = jobs[index + 1]["times"]["start"] if index + 1 < len(jobs) else math.inf
        span = _range(events, start, stop)
        hold = next((r["t"] for r in reversed(_range(events, prior, times.get("camera_open") or start))
                     if r["stage"] == "line_calibration_hold" and r.get("session") == job.get("session")), None)
        resume = next((e for e in span if e["stage"] == "line_resume"
                       and e.get("revision") == job.get("revision")
                       and e.get("session") == job.get("session")), None)
        first, before, during = None, None, None
        if resume:
            after = [r for r in _range(adopted, resume["t"], stop)
                     if r["session"] == job.get("session") and r["revision"] == job.get("revision")
                     and r["source_t"] is not None]
            first = next((r for r in after if r["source_t"] >= resume["t"]), None)
            before = sum(r["source_t"] < resume["t"] for r in after)
            if hold is not None:
                during = sum(hold < r["t"] < resume["t"] for r in _range(adopted, hold, resume["t"]))
        yield {
            **{k: job.get(k) for k in ("tag_id", "job", "revision", "operation", "window", "outcome", "times",
                                      "seen", "accepted", "detections", "camera_released", "identity_matched",
                                      "transform_error", "hover")},
            "controller_at_apply": _handover(record, active) if active is not None else None,
            "line_hold_t": hold, "adopted_during_hold": during, "pre_resume_images_adopted": before,
            "line_resume_t": resume["t"] if resume else None, "first_fresh_adoption": first,
            "resume_to_adoption_s": first["t"] - resume["t"] if first else None,
        }


def _settled(times, position, velocity, goal, limits):
    """Independent FDM check against the nominal goal. The onboard reference can be line-adjusted."""
    keys = ("waypoint_tolerance", "waypoint_arrival_speed_tolerance", "waypoint_hold_seconds")
    if not all(k in limits for k in keys):
        return None
    distance, speed, required = (limits[k] for k in keys)
    inside = (np.linalg.norm(position - goal[:3], axis=1) < distance) & (velocity <= speed)
    # A missing stretch of evidence breaks the hold even if both endpoints were stationary.
    breaks = np.diff(times) > MAX_ALIGNMENT_S
    starts = np.flatnonzero(inside & np.r_[True, ~inside[:-1] | breaks])
    ends = np.flatnonzero(inside & np.r_[~inside[1:] | breaks, True])
    valid = np.flatnonzero(times[ends] - times[starts] >= required)
    if len(valid):
        return float(times[starts[valid[0]]])
    return None


def _segment(record, start, stop, previous, target):
    """Keep nominal path, controller reference and EKF errors against FDM separate."""
    track = _range(record.streams["truth"], start, stop)
    if not track:
        return {"samples": 0}
    source = _trajectory(track)
    times, poses = source
    position = poses[:, :3]
    velocity = np.fromiter((math.hypot(*r["velocity"]) for r in track), dtype=float)
    limits = record.manifest.get("preflight", {}).get("onboard", {})
    goal = [target[k] for k in "xyz"] + [0.0, 0.0, math.radians(target.get("yaw_deg", 0))]
    settled = _settled(times, position, velocity, goal, limits)
    result = {
        "samples": len(track), "physical_endpoint": _pose_error(poses[-1], goal),
        "speed_m_s": _distribution(velocity, times), "endpoint_speed_m_s": float(velocity[-1]),
        "nominal_settle_s": settled - start if settled is not None else None,
    }
    if previous:
        origin = np.array([previous[k] for k in "xyz"])
        axis = np.asarray(goal[:3]) - origin
        length = np.linalg.norm(axis)
        horizontal = np.linalg.norm(axis[:2])
        if horizontal >= 0.02:  # Same directed-axis threshold as line.score.legs.
            normal = np.array([-axis[1], axis[0]]) / horizontal
            lateral = (position[:, :2] - origin[:2]) @ normal
            result["lateral_abs_m"] = _distribution(np.abs(lateral), times)
            result["lateral_signed_mean_m"] = float(lateral.mean())
        if length:
            beyond = (position - goal[:3]) @ (axis / length)
            result["overshoot_m"] = max(0.0, float(beyond.max()))
    for stream, key in (("reference", "tracking"), ("ekf", "ekf")):
        rows = _range(record.streams[stream], start, stop)
        if not rows:
            continue
        t, xy, yaw, _, valid = _error_arrays(source, rows, (0.0, 0.0))
        height = np.fromiter((r["pose"][2] for r, ok in zip(rows, valid, strict=True) if ok), dtype=float)
        z = height - np.interp(t[valid], times, poses[:, 2])
        result[key] = {
            f"{stream}_samples": len(t), "unresolved": int((~valid).sum()),
            "xy_m": _distribution(xy[valid], t[valid]),
            "height_abs_m": _distribution(np.abs(z), t[valid]),
            "yaw_abs_deg": _distribution(np.abs(np.degrees(yaw[valid])), t[valid]),
        }
    return result


def _executions(record, summary, adopted, gaps):
    """Bound each ticket independently, including multiple flights on one resident graph."""
    events = record.streams["events"]
    jobs = [j["times"]["start"] for j in summary.get("jobs", [])]
    submissions = [r for r in events if r["stage"] == "submitted"]
    last = record.streams["truth"][-1]["t"] if record.streams["truth"] else 0.0
    for order, submitted in enumerate(submissions):
        ticket = submitted["ticket"]
        points = (submitted["points"] if "request" in submitted else
                  record.manifest["scene"]["waypoints"])
        profile = submitted.get("profile") or submitted.get("request", {}).get("profile")
        limit = submissions[order + 1]["t"] if order + 1 < len(submissions) else last
        edges = [e for e in _range(events, submitted["t"], limit)
                 if e.get("command") == "waypoints" and e.get("sequence") == ticket
                 and (e["stage"] == "leg" or e.get("final"))]
        final = next((e for e in edges if e.get("final")), None)
        stop = final["t"] if final else limit
        states = _range(record.streams["status"], submitted["t"], stop)
        confirmed = [r for r in states if r.get("locked") and
                     [r.get(k) for k in ("strategy", "locked_generator", "locked_tracker")] == profile]
        segments = []
        for entry, following in pairwise(edges):
            index = entry["waypoint"]
            if entry["stage"] != "leg" or not 0 <= index < len(points):
                continue
            start, end = entry["t"], following["t"]
            # Use the same approach cut as line.score.legs, before a hold can rebase.
            approach = min([end] + [t for t in jobs if start < t < end])
            target = points[index]
            previous = points[index - 1] if index else None
            adoption = next((row for row in _range(adopted, start, approach)
                             if row["segment"] == index + 1 and row["source_t"] is not None
                             and row["source_t"] >= start), None)
            recovered = [g for g in gaps if g.get("segment") == index + 1
                         and start <= g["lost_s"] <= g["adopted_s"] < approach]
            segments.append({
                "waypoint_index": index + 1, "start_s": start, "end_s": end, "approach_end_s": approach,
                **{k: target.get(k) for k in ("kind", "aisle_id", "level", "direction", "tag_id", "photo_no")},
                "target": [target[k] for k in "xyz"] + [target.get("yaw_deg", 0)],
                "first_fresh_line_s": adoption["t"] - start if adoption else None,
                "line_reacquisition_s": _distribution([g["duration_s"] for g in recovered],
                                                      [g["adopted_s"] for g in recovered]),
                **_segment(record, start, approach, previous, target),
            })
        yield {"ticket": ticket, "profile": profile, "requested": len(points), "terminal": final,
               "lock_samples": len(states), "locked_matching": len(confirmed),
               "lock_verified": bool(states) and len(confirmed) == len(states), "segments": segments}


def _exposures(record):
    """Read event identities only. The media verifier owns video decoding and file checks."""
    manifest = record.manifest
    rounds = manifest.get("inspections") or [manifest.get("inspection", {})]
    for item in rounds:
        if not item:
            continue
        directory = record.path / item.get("directory", "media")
        events, inventory = directory / "events.jsonl", directory / "inventory.json"
        if not all(path.resolve().is_relative_to(record.path) for path in (events, inventory)):
            raise ValueError("媒体索引路径超出本次记录")
        if events.is_file():
            with events.open(encoding="utf-8") as stream:
                for line in stream:
                    if line.endswith("\n"):
                        yield json.loads(line)
        elif inventory.is_file():
            for entry in json.loads(inventory.read_text()):
                metadata = entry.get("metadata", {})
                if "waypoint_index" in metadata and metadata.get("exposure"):
                    yield metadata


def _captures(record):
    """Pair each original event with its exact physics tick and one matching onboard trigger."""
    captures, occurrences, expected = defaultdict(list), defaultdict(int), {}
    for row in record.streams["events"]:
        if row["stage"] == "gimbal_capture":
            captures[row["mission_sequence"], row["sequence"]].append(row)
            occurrences[row["mission_sequence"], row["waypoint_index"]] += 1
        elif row["stage"] == "submitted" and row.get("photo_nos"):
            expected[row["ticket"]] = row["photo_nos"]
    points = record.manifest["scene"]["waypoints"]
    exposures = defaultdict(list)
    for row in _exposures(record):
        exposures[row["mission_sequence"], row["sequence"]].append(row)
    for key in sorted(captures.keys() | exposures.keys()):
        requested, saved = captures[key], exposures[key]
        result = {"ticket": key[0], "sequence": key[1], "triggers": len(requested), "imagesets": len(saved)}
        if len(requested) == len(saved) == 1:
            event, photo = requested[0], saved[0]
            index = photo["waypoint_index"]
            names = expected.get(key[0])
            planned = names[index - 1] if names and 1 <= index <= len(names) else None
            stamps = {v["sample_ns"] for v in photo.get("images", {}).values()}
            t = photo["exposure"].get("t")
            truth = record.at("truth", t, 0.0) if t is not None else None
            result.update(waypoint_index=index, t=t, photo_no=photo["photo_no"], command_id=photo["command_id"],
                          cameras=sorted(photo.get("images", {})), triggers_at_waypoint=occurrences[key[0], index])
            if (truth and (not stamps or stamps == {truth["stamp_ns"]})
                    and 1 <= index <= len(points) and index == event["waypoint_index"]
                    and occurrences[key[0], index] == 1 and (not names or planned == photo["photo_no"])
                    and photo["photo_no"] == event["photo_no"] and truth["stamp_ns"] >= event["arrival_ns"]):
                point = points[index - 1]
                target = [point[k] for k in "xyz"] + [0.0, 0.0, math.radians(point.get("yaw_deg", 0))]
                result.update(error=_pose_error(truth["pose"], target), speed_m_s=math.hypot(*truth["velocity"]),
                              request_to_exposure_ms=(truth["stamp_ns"] - event["arrival_ns"]) * 1e-6)
        result["resolved"] = "error" in result
        yield result


def audit(path):
    """Summarize flight evidence independently of business and coverage verdicts."""
    data = current(path)
    record = data.recording() if data else Recording(path, metrics_only=True)
    if record.manifest["mode"] != "sitl":
        raise ValueError("仅支持本地 SITL 记录")
    summary = json.loads((record.path / "metrics.json").read_text())
    readers, adopted = _readers(record)
    jobs = list(_calibrations(record, summary, adopted))
    media = record.manifest.get("inspection", {})
    resolution = dict(summary.get("resolution") or {})
    if resolution.get("alignment_s") and record.streams["truth"]:
        # Same FDM time/rounding bound as metrics.resolution, applied vertically.
        vz = max(abs(r["velocity"][2]) for r in record.streams["truth"])
        resolution["z_m"] = vz * resolution["alignment_s"] + 1e-6
        resolution["xyz_m"] = math.hypot(resolution["xy_m"], resolution["z_m"])
    events = record.streams["events"]
    gaps = list(reacquisitions(events))
    for gap in gaps:
        gap["duration_s"] = gap["adopted_s"] - gap["lost_s"]
        # The line task counter is independent of the command ticket. Recover
        # the leg only from an unambiguous adoption event on the recording clock.
        matches = [e for e in _range(events, gap["adopted_s"], gap["adopted_s"])
                   if e["stage"] == "line_reacquired" and e.get("frame") == gap["adopted_frame"]]
        if len(matches) == 1:
            gap["segment"] = matches[0].get("segment")
    return {
        "schema": 1, "record": record.path.name, "status": record.manifest["status"],
        "identity": _identity(record.manifest, events), "resolution": resolution,
        "camera": _camera(record.streams), "errors": summary.get("errors"),
        "outcome": {"terminal": media.get("terminal"), "photos": media.get("photos"),
                    "downcam_drops": summary.get("camera", {}).get("dropped"), "media_drops": media.get("dropped"),
                    "landed": summary.get("landed"), "waypoints": len(summary.get("waypoints", [])),
                    "collision": (summary.get("clearance") or {}).get("collision"),
                    "clearance_m": (summary.get("clearance") or {}).get("clearance_m")},
        "layout_hash": record.manifest["scene"].get("layout_hash"),
        "plan_hash": record.manifest["scene"].get("inspection_plan", {}).get("plan_hash"),
        "flight_clock": summary.get("timing"), "thresholds": record.manifest.get("preflight", {}).get("onboard"),
        "control": _control(record), "localization": _chain(record),
        "dataflash": _dataflash(record), "readers": readers,
        "jobs": jobs, "calibration": {
            "jobs": len(jobs), "windows": [j["window"] for j in jobs],
            "seen": sorted({tag for j in jobs for tag in j["seen"]}),
            "applied": sum(j["times"].get("active") is not None for j in jobs),
            "matched": sum(j["identity_matched"] is True for j in jobs),
            "fused": sum(j["times"].get("fused") is not None for j in jobs),
            "released": sum(j["camera_released"] is True for j in jobs),
        },
        "reacquisitions": gaps, "executions": list(_executions(record, summary, adopted, gaps)),
        "captures": list(_captures(record)), "failures": summary.get("failures"),
        "landing": _landing(record.streams["status"], events, record.manifest),
    }


def main():
    parser = argparse.ArgumentParser(description="复核原十点或多廊 SITL 控制与订阅证据")
    parser.add_argument("record", nargs="?", type=Path)
    parser.add_argument("--baseline", nargs="+", type=Path, help="一组相同输入的基线记录")
    parser.add_argument("--candidate", nargs="+", type=Path, help="相同输入的待比较记录")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.baseline and not args.record:
        from .flight_comparison import compare

        baseline = [audit(p) for p in args.baseline]
        candidate = [audit(p) for p in args.candidate or []]
        result = compare(baseline, candidate)
    elif args.record and not args.baseline and not args.candidate:
        result = audit(args.record)
    else:
        parser.error("请传入单次记录，或用 --baseline 和可选的 --candidate 分组")
    if args.output:
        write_json(args.output, result)
    else:
        print(json.dumps(result, allow_nan=False, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
