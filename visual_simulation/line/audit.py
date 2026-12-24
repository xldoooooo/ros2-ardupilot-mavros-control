"""Independent analysis of consumed observations, Tag handovers and physical motion.

All truth access lives outside the process that estimates the line. Recreate
each residual from the physical raw line, never the last lateral command.
"""

from __future__ import annotations

import math
from collections import Counter

import numpy as np

from ..coordinates import rotate_xy, wrap
from ..phases import _state
from .collect import trace

FOLLOW = ("observed", "extension")
CONTROL = (*FOLLOW, "straight", "returning")


def camera_intervals(record):
    """Pair actual streaming lifetimes, including shutdown after the last control tick."""
    intervals = []
    opened = None
    for e in record.streams["events"]:
        if e["stage"] == "line_open":
            if opened is not None:
                return None
            opened = e["t"]
        elif e["stage"] == "line_close":
            if opened is None or e["t"] < opened:
                return None
            intervals.append((opened, e["t"]))
            opened = None
    return intervals if opened is None else None


def camera_window(rows, owners, opened, closed, fused, resume):
    """Separate historical exclusive handovers from continuing shared readers."""
    prior = next((r for r in reversed(rows) if opened and r["t"] <= opened
                  and r["event"] in ("released", "calibration_hold", "fused", "stop")), {})
    shared = prior.get("event") == "calibration_hold"
    # Search may use the line until the formal Tag job starts. On a successful
    # fusion the next leg may use the rebased raw history while awaiting fresh pixels.
    begin = opened if shared else prior.get("t")
    end = (fused if shared else resume) or np.inf
    during = sum(r["event"] in CONTROL and (begin or 0.) < r["t"] < end for r in rows)
    overlaps = [(a, b) for a, b in owners or () if b > (begin or 0.) and a < end]
    valid = bool((shared or prior.get("event") == "released") and opened and closed
                 and opened <= closed and owners is not None)
    if shared:
        # An initial calibration can precede activation. Once active, a successful
        # job must not interrupt the line reader. Cancellation may close it early.
        required_until = closed if fused else opened
        if any(a < opened for a, _ in owners or ()):
            valid = valid and any(a <= opened and b >= required_until for a, b in overlaps)
    else:
        valid = valid and not overlaps
    return prior, shared, valid, during, len(overlaps)


def residual(row, a, b, transform):
    """Reconstruct the directed line in the applied basis at the logged control station."""
    axis = np.subtract(b, a)
    axis = axis / np.linalg.norm(axis)
    left = np.array([-axis[1], axis[0]])
    tx, ty, yaw = transform
    point = np.add(rotate_xy(row["raw_point"], yaw), [tx, ty]) - a
    tangent = np.asarray(rotate_xy(row["raw_direction"], yaw))
    if tangent @ axis < 0:
        tangent = -tangent
    angle = math.atan2(tangent @ left, tangent @ axis)
    delta = 0.0
    if row["span_m"] >= 0.45 and row["qualities"][1] >= 0.5:
        delta = (row["station_m"] - point @ axis) * math.tan(angle)
    return float(point @ left + np.clip(delta, -0.16, 0.16)), angle


def world_line(record, row, t):
    """Show the measured line in physical axes using simultaneous raw and truth poses."""
    raw = record.at("raw", t, 0.020)
    truth = raw and record.at("truth", raw["t"], 0.020)
    if not truth or not row.get("raw_point"):
        return None
    yaw = truth["pose"][5] - raw["pose"][5]
    offset = np.subtract(row["raw_point"], raw["pose"][:2])
    point = np.add(truth["pose"][:2], rotate_xy(offset, yaw))
    return point, np.array(rotate_xy(row["raw_direction"], yaw))


def visibility_error(record, row, frame):
    """Error of the fitted geometry at the centre of the visible strip, independent of flight error."""
    estimate = world_line(record, row, frame["t"])
    if estimate is None or not frame["annotations"]["lines"]:
        return None
    centre, vector = estimate
    strip = max(frame["annotations"]["lines"], key=lambda line: line["length_m"])
    points = np.array(strip["points"])
    direction = points[-1] - points[0]
    if np.linalg.norm(direction) < 1.0e-6:
        return None
    distance = abs((points.mean(axis=0) - centre) @ [-vector[1], vector[0]])
    angle = math.atan2(direction @ [-vector[1], vector[0]], direction @ vector)
    return float(distance), abs(math.degrees(wrap(2 * angle))) / 2


def inspect(record, jobs):
    """Trace source identity, exclusivity, ages and re-expression for each deliberate use."""
    rows = record.streams["line"]
    decisions = Counter(r["event"] for r in rows)
    frames = {f["stamp_ns"]: f for f in record.streams["frames"]}
    images = {f["stamp_ns"]: f for f in record.streams["line_image"]}
    mission = record.manifest["experiment"]
    points = [[p["x"], p["y"]] for p in record.manifest["scene"]["waypoints"]]
    # The shove scenario submits W0 as its own task. The next command's first
    # segment starts at the measured hover, not exactly at W0. Keep the ideal
    # W0–W1 axis for flight scores and use the captured input for this arithmetic check.
    origins, arrival_ages = {}, []
    for packet in trace(record.path / "logs" / "line-input.jsonl"):
        state = packet.get("state")
        if not state:
            continue
        if state["segment"] == 1:
            origins.setdefault(state["task"], state["start"])
        if state["raw_arrival_ns"] > 0:
            arrival_ages.append((state["now_ns"] - state["raw_arrival_ns"]) * 1.0e-6)
    transforms = {(j["session"], j["revision"]): j["transform_error"].get("measured") for j in jobs}
    errors, visual, ages, issues = [], [], [], Counter()
    owners = camera_intervals(record)
    if owners is None:
        issues["camera_lifetime"] += 1
    elif mission.get("strategy") == "line":
        if not owners:
            issues["never_opened"] += 1
    elif owners:
        issues["unexpected_camera"] += 1
    distance = duration = shift = 0.0
    previous = 0
    for row in rows:
        if row["event"] not in FOLLOW:
            continue
        distance = max(distance, row["travel_m"])
        duration = max(duration, row["age_s"])
        shift = max(shift, abs(row["shift_m"]))
        if row["event"] == "observed":
            stamp = row["stamp_ns"]
            source = images.get(stamp, {})
            reply = source.get("reply", {})
            if (
                not source.get("sent")
                or stamp != row["frame_ns"]
                or stamp <= previous
                or not 0 <= row["age_s"] <= 0.120
                or any(reply.get(k) != row[k] for k in ("task", "segment", "session", "revision"))
                or (reply.get("geometry") or {}).get("point") != row["raw_point"]
            ):
                issues["source"] += 1
            previous = stamp
            ages.append(row["age_s"])
            frame = frames.get(stamp)
            if not frame or not frame["annotations"].get("valid"):
                issues["missing_frame_truth"] += 1
            elif not frame["annotations"]["lines"]:
                issues["false_adoption"] += 1
            elif (error := visibility_error(record, row, frame)) is not None:
                visual.append(error)
        leg = row["segment"] - 1 + int(bool(mission["baseline_hold_s"]))
        if not 0 < leg < len(points):
            continue
        transform = (
            transforms.get((row["session"], row["revision"]))
            if row["revision"]
            else [*mission["offset"][:2], 0.0]
        )
        if transform is None or "station_m" not in row:
            issues["basis_unknown"] += 1
            continue
        start = points[leg - 1]
        if mission["baseline_hold_s"] and row["segment"] == 1:
            start = origins.get(row["task"])
            if start is None:
                issues["missing_task_origin"] += 1
                continue
        value, angle = residual(row, start, points[leg], transform)
        error = abs(value - row["residual_m"]), abs(wrap(angle - row["heading_rad"]))
        errors.append(error)
        if max(error) > 1.0e-9:  # Logging preserves doubles. This checks arithmetic, not physical accuracy.
            issues["basis"] += 1
    if any(row["log_dropped"] for row in rows) or record.manifest.get("line_counts", {}).get("unmatched"):
        issues["missing_log"] += 1
    if mission.get("strategy", "straight").startswith("line"):
        if not decisions["start"] or not decisions["stop"]:
            issues["missing_control"] += 1
        if decisions["applied"] != len(jobs) or decisions["fused"] != len(jobs):
            issues["missing_handover"] += 1
    if mission.get("strategy") == "line_no_camera" and (images or decisions["observed"]):
        issues["unexpected_camera"] += 1
    if mission.get("line_exit_after_s") and not any(
        r["stage"] == "line_injected_exit" for r in record.streams["events"]
    ):
        issues["missing_exit"] += 1
    return {
        "decisions": dict(decisions),
        "issues": dict(issues),
        "checks": len(errors),
        "camera_intervals": len(owners) if owners is not None else None,
        "raw_arrival_age_max_ms": max(arrival_ages, default=None),
        "raw_arrival_age_p99_ms": float(np.percentile(arrival_ages, 99)) if arrival_ages else None,
        "max_residual_error_m": max((e[0] for e in errors), default=None),
        "max_heading_error_rad": max((e[1] for e in errors), default=None),
        "visual_samples": len(visual),
        "history_s": duration,
        "travel_m": distance,
        "max_shift_m": shift,
        "age_max_s": max(ages, default=None),
        "visual_max_m": max((v[0] for v in visual), default=None),
        "visual_p95_m": float(np.percentile(visual, 95, axis=0)[0]) if visual else None,
        "visual_p95_deg": float(np.percentile(visual, 95, axis=0)[1]) if visual else None,
    }


def window(record, data, start, end):
    """Compare the same physical axes across an EKF reference change, using same-cycle samples."""
    if start is None or end is None or end <= start:
        return {}
    idx = (data["t"] >= start) & (data["t"] < end)
    if not np.any(idx):
        return {}
    # All shipped Tag comparisons fly along ±X. Resolve lateral motion on the actual route.
    points = record.manifest["scene"]["waypoints"]
    leg = next((r for r in reversed(record.streams["events"]) if r["stage"] == "leg" and r["t"] <= start), {})
    i = max(1, leg.get("waypoint", 1))
    normal = np.array([points[i - 1]["y"] - points[i]["y"], points[i]["x"] - points[i - 1]["x"]])
    normal = normal / np.linalg.norm(normal)
    xy, yaw = data["xy"][idx], data["yaw"][idx]
    anchors = []
    for row in record.streams["reference"]:
        if not start <= row["t"] < end:
            continue
        entry = _state(record, row["t"])
        if entry and "physical_anchor" in entry:
            anchors.append(entry["physical_anchor"])
    values = {
        "start_s": start,
        "duration_s": end - start,
        "references": len(anchors),
        "truth_lateral_m": float(max(abs((xy - xy[0]) @ normal))),
        "truth_yaw_deg": float(max(abs(np.degrees(yaw - yaw[0])))),
        "speed_m_s": float(max(data["speed_m_s"][idx])),
        "accel_m_s2": float(np.nanmax(data["accel_m_s2"][idx])),
    }
    if len(anchors) >= 2:
        a = np.asarray(anchors)
        step = np.diff(a[:, :2], axis=0)
        values.update(
            ref_lateral_m=float(max(abs((a[:, :2] - a[0, :2]) @ normal))),
            ref_step_m=float(max(np.linalg.norm(step, axis=1))),
            ref_yaw_deg=float(max(abs(np.degrees(np.unwrap(a[:, 2]) - a[0, 2])))),
        )
    return values


def handovers(record, jobs, data):
    """Check order in the native clock. ROS status messages may arrive after a new leg."""
    rows = record.streams["line"]
    owners = camera_intervals(record)
    is_line = record.manifest["experiment"].get("strategy", "straight").startswith("line")
    phases = []
    reports = []
    for i, job in enumerate(jobs):
        t = job["times"]
        at = t["active"]
        if at is None:
            reports.append({"job": i + 1, "verified": False})
            continue
        advance = t["next_leg"] or t["terminal"]
        verified = bool(
            job["identity_matched"]
            and job["camera_released"]
            and job["accepted"]
            and t["fused"]
            and t["final_sample"]
            and advance
        )
        native = [r for r in rows if r["revision"] == job["revision"] and r["session"] == job["session"]]
        markers = {r["event"]: r["t"] for r in native if r["event"] in ("applied", "fused", "resume")}
        fused = markers.get("fused") or (min(advance, t["fused"]) if verified else None)
        result = dict(
            job=i + 1,
            operation=job["operation"],
            tag_id=job["tag_id"],
            session=job["session"],
            revision=job["revision"],
            applied_s=at,
            stable_s=fused,
            ack_s=t["ack"],
            **dict(zip(("tx_m", "ty_m", "yaw_rad"), job["transform_error"].get("measured", []))),
        )
        if is_line:
            resume = markers.get("resume")
            prior, shared, valid, during, overlap = camera_window(
                rows, owners, t["camera_open"], t["release"], fused, resume)
            result.update(
                released_s=None if shared else prior.get("t"),
                shared=shared,
                resume_s=resume,
                decisions_in_hold=during,
                tag_camera_open_s=t["camera_open"],
                tag_camera_close_s=t["release"],
                overlapping_streams=overlap,
                final_sample_s=t["final_sample"],
            )
            verified = bool(
                verified
                and valid
                and not during
                and t["release"] <= markers.get("applied", -1) <= fused
                and (resume >= fused if resume else t["next_leg"] is None)
            )
            # Do not borrow a previous leg's evidence for a calibration without incoming history.
            before = next(
                (
                    r
                    for r in reversed(rows)
                    if r["event"] in FOLLOW and r["t"] < at and r["segment"] == prior.get("segment")
                ),
                None,
            )
            after = next((r for r in native if r["event"] in FOLLOW), None)
            seen = next((r for r in native if r["event"] == "observed"), None)
            if before:
                result.update(before_m=before["residual_m"], before_shift_m=before["shift_m"])
            if after and resume:
                inherited = before is not None and all(
                    before[k] == after[k] for k in ("session", "stamp_ns", "raw_point", "raw_direction")
                )
                result.update(
                    inherited=inherited,
                    first=after["event"],
                    after_m=after["residual_m"],
                    first_shift_m=after["shift_m"],
                    history_age_s=after["age_s"],
                    history_travel_m=after["travel_m"],
                )
                if seen:
                    result.update(observed_after_s=seen["t"] - resume, observed_m=seen["residual_m"])
                verified = verified and after["t"] >= resume
            if t["next_leg"] is None and (resume or after):
                verified = False
        result["verified"] = verified
        reports.append(result)
        intervals = [("before", max(t["start"], at - 1.0), at), ("fusion", at, fused)]
        if fused and t["next_leg"]:
            intervals.append(("resume", fused, fused + 1.0))
        for phase, start, end in intervals:
            phases.append(dict(job=i + 1, phase=phase, **window(record, data, start, end)))
    return reports, phases
