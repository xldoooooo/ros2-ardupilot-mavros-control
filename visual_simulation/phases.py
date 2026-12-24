"""Evidence-based calibration and flight metrics. Works on incomplete journals too."""

from __future__ import annotations

import itertools
from bisect import bisect_left, bisect_right
from math import degrees, dist, hypot, radians

from .coordinates import extnav_pose, rotate_xy, true_correction, wrap
from .recording import TIME


def _range(rows, a, b):
    return rows[bisect_left(rows, a, key=TIME) : bisect_right(rows, b, key=TIME)]


def _find(rows, stage, **keys):
    return next((r for r in rows if r["stage"] == stage and all(r.get(k) == v for k, v in keys.items())), {})


def _diff(end, start):
    return end - start if end is not None and start is not None else None


def _pose_error(pose, truth):
    return {
        "xy_m": dist(pose[:2], truth[:2]),
        "z_m": pose[2] - truth[2],
        "yaw_deg": degrees(wrap(pose[5] - truth[5])),
    }


def _state(record, t):
    """Bring a same-cycle reference error into physical axes. Keep the original reference."""
    if t is None:
        return None
    truth = record.at("truth", t, 0.020)
    if not truth:
        return None
    actual = truth["pose"]
    out = {"t": t, "truth": actual, "errors": {}}
    for name in ("raw", "extnav", "ekf"):
        sample = record.at(name, t, 0.060)
        if sample:
            # Estimate and truth belong to the same time, even when streams are decimated.
            ref = record.at("truth", sample["t"], 0.020)
            if ref:
                out["errors"][name] = _pose_error(sample["pose"], ref["pose"])
                if name == "raw":
                    local = extnav_pose(sample["pose"], record.manifest["experiment"]["offset"])
                    out["errors"]["local"] = _pose_error(local, ref["pose"])
    reference, control = (record.at(k, t, 0.020) for k in ("reference", "control"))
    if not (reference and control and reference["stamp_ns"] == control["stamp_ns"]):
        return out
    matched = record.at("truth", reference["t"], 0.020)
    if not matched:
        return out
    actual, ref = matched["pose"], reference["pose"]
    rotation = wrap(actual[5] - control["attitude"][2])
    delta = rotate_xy([ref[i] - control["position"][i] for i in (0, 1)], rotation)
    out.update(
        reference_t=reference["t"],
        reference=ref,
        physical_anchor=[actual[0] + delta[0], actual[1] + delta[1], wrap(ref[5] + rotation)],
    )
    return out


def motion(record, start, end):
    """Net and peak physical XY and heading change during a bounded hold interval."""
    if start is None or end is None or end <= start:
        return None
    rows = _range(record.streams.get("truth", []), start, end)
    if len(rows) < 2:
        return None
    if (
        rows[0]["t"] - start > 0.020
        or end - rows[-1]["t"] > 0.020
        or any(b["t"] - a["t"] > 0.020 for a, b in itertools.pairwise(rows))
    ):
        return None
    a, b = rows[0]["pose"], rows[-1]["pose"]
    tilt = []
    for estimate in _range(record.streams.get("ekf", []), start, end):
        actual = record.at("truth", estimate["t"], 0.020)
        if actual:
            tilt.append(degrees(dist(actual["pose"][3:5], estimate["pose"][3:5])))
    return {
        "start": start,
        "end": end,
        "duration_s": end - start,
        "samples": len(rows),
        "dx_m": b[0] - a[0],
        "dy_m": b[1] - a[1],
        "displacement_m": dist(a[:2], b[:2]),
        "peak_xy_m": max(dist(a[:2], r["pose"][:2]) for r in rows),
        "peak_speed_m_s": max(hypot(*r["velocity"][:2]) for r in rows),
        "peak_ekf_tilt_error_deg": max(tilt, default=None),
        "peak_yaw_deg": max(abs(degrees(wrap(r["pose"][5] - a[5]))) for r in rows),
        "yaw_deg": degrees(wrap(b[5] - a[5])),
    }


def _job(record, job, entries, stop):
    rows = [e for e in entries if e.get("job") == job]
    first = _find(rows, "job") or _find(rows, "start") or rows[0]
    results = [r for r in record.streams.get("results", []) if r["job"] == job]
    accepted = [r for r in results if r["valid"]]
    active, ack, final = [_find(rows, k) for k in ("active", "ack", "final_sample")]
    result = next((r for r in rows if "applied" in r), {})
    committed = _find(rows, "window")
    times = {
        name: _find(rows, name).get("t")
        for name in ("ack", "active", "application", "final_sample", "fusion_wait", "fused")
    }
    leg = next((e for e in entries if first["t"] < e["t"] < stop and e["stage"] == "leg"), {})
    finish = next(
        (
            e
            for e in entries
            if first["t"] < e["t"] < stop and e.get("command") == "waypoints" and e.get("final")
        ),
        {},
    )
    times.update(
        start=first["t"],
        camera_open=_find(rows, "camera", action="open").get("t"),
        release=_find(rows, "camera", action="release").get("t"),
        finished=_find(rows, "job_finished").get("t"),
        result=result.get("t"),
        detection=results[0]["t"] if results else None,
        accepted=accepted[0]["t"] if accepted else None,
        estimated=_find(rows, "estimate").get("t"),
        next_leg=leg.get("t"),
        terminal=None if leg else finish.get("t"),
    )
    applied = times["active"]
    identity = None
    if active and final:
        identity = bool(
            final.get("final_available")
            and final.get("final_valid")
            and final["final_session"] == active["session"]
            and final["final_revision"] == active["revision"]
            and active["valid"]
        )
    end = times["next_leg"] or times["terminal"]
    hover = {}
    error = {}
    if applied is not None:
        next_time = end or times["fused"] or stop
        reference = _range(record.streams.get("reference", []), first["t"], next_time)
        before = [r["t"] for r in reference if r["t"] < applied and r["calibration"]]
        after = [r["t"] for r in reference if r["t"] >= applied and r["calibration"]]
        raw = record.at("raw", applied, 0.020) or record.at("raw_held", applied, 0.020)
        if raw and "bias" in raw:
            expected = true_correction(raw["bias"], record.manifest["experiment"]["offset"])
            estimate = active["transform"]
            error.update(
                known=expected,
                measured=estimate,
                injection_t=raw["t"],
                xy_m=dist(estimate[:2], expected[:2]),
                yaw_deg=degrees(wrap(estimate[2] - expected[2])),
            )
        hover["start"] = _state(record, first["t"])
        if before:
            hover["before"] = _state(record, before[-1])
        if after:
            # A 10 Hz status can trail the command advancing a leg. Use the final
            # 100 Hz calibration tick only when independently confirmed as fused.
            sample = next((t for t in after if t >= applied + 0.10), after[0])
            hover["waiting"] = _state(record, sample)
            if times["fused"] is not None:
                hover["stable"] = _state(record, after[-1])
            hover["physical"] = motion(record, applied, after[-1])
        if leg:
            hover["next_leg"] = _state(record, leg["t"] + 0.010)
        a, b = [(hover.get(k) or {}).get("physical_anchor") for k in ("before", "stable")]
        if a and b:
            hover.update(anchor_change_m=dist(a[:2], b[:2]), anchor_yaw_deg=degrees(wrap(b[2] - a[2])))
    diagnostic = [
        r
        for r in entries
        if r["stage"] == "fusion_sample"
        and first["t"] <= r["t"] < stop
        and r["revision"] == active.get("revision")
    ]
    return {
        "job": job,
        "tag_id": first.get("tag_id"),
        "operation": first.get("operation"),
        "instance": first.get("instance"),
        "session": first.get("session"),
        "revision": active.get("revision"),
        "window_revision": committed.get("window_revision"),
        "window": committed.get("window"),
        "times": times,
        "identity_matched": identity,
        "initial_final_available": active.get("final_available"),
        "initial_final_revision": active.get("final_revision"),
        "initial_final_session": active.get("final_session"),
        "initial_final_valid": active.get("final_valid"),
        "final_session": final.get("final_session"),
        "final_revision": final.get("final_revision"),
        "final_valid": final.get("final_valid"),
        "fusion_diagnostics": diagnostic,
        "detections": len(results),
        "accepted": len(accepted),
        "seen": sorted({n for r in results for n in r["quality"]["seen_ids"]}),
        "reasons": sorted({r["reason"] for r in results if r.get("reason")}),
        "application": result.get("application"),
        "camera_released": result.get("camera_released"),
        "match_ms": result.get("match_ms") if times["estimated"] is not None else None,
        "outcome": _find(rows, "job_finished").get("outcome"),
        "ack_to_sample_s": _diff(times["final_sample"], ack.get("t")),
        "ack_to_fused_s": _diff(times["fused"], ack.get("t")),
        "ack_to_advance_s": _diff(end, ack.get("t")) if times["fused"] is not None else None,
        "transform_error": error or None,
        "hover": hover or None,
    }


def _waypoints(record, events):
    """Score the end of each commanded leg against its original absolute target."""
    points = record.manifest["scene"]["waypoints"]
    active, result, start = None, [], None
    for e in events:
        if e["stage"] == "submitted" and "request" in e:
            # A resident station may fly several different edited routes.
            points = e["points"]
            active = None
            continue
        leg = e["stage"] == "leg"
        if not leg and not (e.get("command") == "waypoints" and e.get("final")):
            continue
        if active is not None and (leg or e["stage"] == "command"):
            goal = points[active]
            target = [goal["x"], goal["y"], goal["z"], 0.0, 0.0, radians(goal.get("yaw_deg", 0.0))]
            state = _state(record, e["t"] - 1e-6)
            if state:
                values = {k: _pose_error(state[k], target) for k in ("truth", "reference") if k in state}
                approach = _range(record.streams.get("reference", []), start, e["t"])
                # Capture the absolute goal before a subsequent calibration rebases the hold.
                before = next((row for row in reversed(approach) if not row.get("calibration")), None)
                if before:
                    values["approach_reference"] = _pose_error(before["pose"], target)
                    physical = record.at("truth", before["t"], 0.020)
                    if physical:
                        values["approach_truth"] = _pose_error(physical["pose"], target)
                result.append(dict(waypoint=active, t=e["t"], target=target, **values))
        active = e.get("waypoint") if leg else None
        start = e["t"]
    return result


def _invariants(record):
    """Match by exact raw stamp. Exclude unobserved and in-flight revision boundaries."""
    streams = record.streams
    truth = {r["stamp_ns"]: r for r in streams.get("truth", [])}
    raw = {r["stamp_ns"]: r for r in streams.get("raw", []) if r.get("valid", True)}
    offset = record.manifest["experiment"]["offset"]
    base = record.manifest["started_ns"]
    changes = [e for e in streams.get("events", []) if e["stage"] in ("session", "active")]
    report = {}
    for name in ("raw", "corrected", "extnav"):
        matched = ambiguous = 0
        xy = z = yaw = 0.0
        twist = []
        for row in streams.get(name, []):
            stamp = row["stamp_ns"]
            if stamp not in raw or stamp not in truth:
                continue
            observation = raw[stamp]
            if name == "raw":
                # Undo the injected bias independently of the active extnav status.
                if "bias" not in row:
                    ambiguous += 1
                    continue
                expected = truth[stamp]["pose"]
                actual = extnav_pose(row["pose"], offset, true_correction(row["bias"], offset))
            else:
                lo = bisect_right(changes, (observation["arrival_ns"] - base) * 1e-9, key=TIME)
                hi = bisect_right(changes, (row["arrival_ns"] - base) * 1e-9, key=TIME)
                if not lo or lo != hi:
                    ambiguous += 1
                    continue
                state = changes[lo - 1]
                transform = state["transform"] if state["valid"] else None
                b = offset if name == "extnav" else [0.0, 0.0, 0.0]
                expected = extnav_pose(observation["pose"], b, transform)
                actual = row["pose"]
                if name == "corrected" and "velocity" in row:
                    twist.append(
                        dist(row["velocity"] + row["gyro"], observation["velocity"] + observation["gyro"])
                    )
            matched += 1
            xy = max(xy, dist(expected[:2], actual[:2]))
            z = max(z, abs(expected[2] - actual[2]))
            yaw = max(yaw, abs(wrap(expected[5] - actual[5])))
        report[name] = {
            "matched": matched,
            "ambiguous": ambiguous,
            "total": len(streams.get(name, [])),
            "max_xy_m": xy if matched else None,
            "max_z_m": z if matched else None,
            "max_yaw_rad": yaw if matched else None,
            "max_body_twist": max(twist, default=None),
        }
    return report


def phases(record):
    """Group positive observations by job. Missing evidence is unknown, never implicit success."""
    events = record.streams.get("events", [])
    jobs = {}
    for e in events:
        if e.get("job") and e["stage"] in ("job", "start", "camera", "active", "application"):
            jobs.setdefault(e["job"], e["t"])
    stops = [*list(jobs.values())[1:], float("inf")]
    clearances = []
    corrections = record.streams.get("correction", [])
    for event in events:
        if event["stage"] != "clear":
            continue
        i = bisect_left(corrections, event["t"], key=TIME)
        before = corrections[i - 1] if i else {}
        after = corrections[i] if i < len(corrections) else {}
        preserved = None
        if before.get("valid") and after:
            preserved = all(before[k] == after[k] for k in ("valid", "session", "revision", "transform"))
        clearances.append(
            {
                "t": event["t"],
                "previous": event.get("window_before"),
                "revision": before.get("revision"),
                "preserved": preserved,
            }
        )
    return {
        "jobs": [_job(record, job, events, stop) for job, stop in zip(jobs, stops)],
        "waypoints": _waypoints(record, events),
        "clears": clearances,
        "invariants": _invariants(record),
        "sessions": list(dict.fromkeys(r["session"] for r in corrections if r["session"])),
        "instances": list(dict.fromkeys(r["instance"] for r in record.streams.get("service", []))),
        "baseline_hold": motion(
            record, _find(events, "baseline_hold").get("t"), _find(events, "baseline_resume").get("t")
        ),
        "failures": [
            {"t": e["t"], "reason": e["detail"]} for e in events if e["stage"] in ("failed", "cancelled")
        ],
        "external_fusion": [
            e["detail"] for e in events if e["stage"] == "fcu" and "using external nav data" in e["detail"]
        ],
    }
