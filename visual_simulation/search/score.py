"""Compare isolated SITL trials from measured controller, service, and FDM streams.

All truth-dependent work happens after shutdown. Search motion is measured on the
final calibration leg, before applying a new world-frame correction.
"""

import argparse
import csv
import hashlib
import json
import math
import re
from itertools import pairwise
from pathlib import Path

import numpy as np
import yaml

from ..experiment import load_experiment
from ..line.audit import camera_intervals, camera_window
from ..phases import _range, _state, motion
from ..recording import Recording, batch_records

MOVING = ("forward", "backward")
# Same 20 ms alignment budget as the platform. Do not differentiate across a dropout.
MAX_GAP_S = 0.020


def fingerprint(record):
    """Only the search switches may change within one scenario, seed, and route."""
    m = record.manifest
    profile = load_experiment(m["experiment"])
    for field in (
        "tag_search",
        "search_step_m",
        "search_dwell_s",
        "search_forward_clearance_m",
    ):
        profile.pop(field)
    control = yaml.safe_load((record.path / "config/control.yaml").read_text())["/**"]["ros__parameters"]
    gate = m["preflight"]
    stamp = {
        "experiment": profile,
        "seed": m["seed"],
        "scene": m["scene"],
        "camera": m["camera"],
        "calibration": m["calibration"],
        "origin": gate["origin"],
        "offset": gate["offset"],
        "simulation_calibration": gate["simulation_calibration"],
        "fcu": gate["parameters"],
        "defaults": m["stack"]["defaults_sha256"],
        "copter": gate["sources"]["sitl"]["sha256"],
        "control": {k: v for k, v in control.items() if not k.startswith("tag_search_")},
    }
    return hashlib.sha256(json.dumps(stamp, sort_keys=True).encode()).hexdigest()[:16]


def _peak(values):
    return max((abs(x) for x in values if math.isfinite(x)), default=None)


def _bounds(data):
    """Check each signal independently. An expected failure can still exceed a bound."""
    checks = {}
    limit = data.get("max_m") if data.get("directions") else None
    for name in ("ref", "controller", "fdm"):
        value = data.get(f"{name}_max_m")
        checks[f"{name}_exceeded"] = bool(value > limit) if value is not None and limit is not None else None
    measured = list(checks.values())
    checks["limit_exceeded"] = True if any(measured) else None if None in measured else False
    return checks


def _image_timing(rows, prefix, ready="arrival_ns"):
    """Count distinct source frames and measure age when each result was observed."""
    stamps = {r["stamp_ns"]: r[ready] for r in rows}
    if len(stamps) < 2:
        return {}
    age_ms = [(received - stamp) * 1e-6 for stamp, received in stamps.items()]
    return {
        prefix + "_hz": (len(stamps) - 1) * 1e9 / (max(stamps) - min(stamps)),
        prefix + "_age_p95_ms": float(np.percentile(age_ms, 95)),
    }


def _delta(values, time):
    dt = np.diff(time)
    return np.divide(
        np.diff(values),
        dt,
        out=np.full(len(dt), np.nan),
        where=(dt > 0) & (dt <= MAX_GAP_S),
    )


def dynamics(rows, axis, prefix):
    """Along-leg peaks. FDM uses source time. The reference supplies acceleration."""
    if len(rows) < 3:
        return {}
    times = np.array([r.get("source_s", r["t"]) for r in rows])
    v = np.array([r["velocity"][:2] for r in rows]) @ axis
    if "acceleration" in rows[0]:
        a = np.array([r["acceleration"][:2] for r in rows]) @ axis
    else:
        a = _delta(v, times)
        times = times[1:]
    return {
        prefix + "_v_mps": _peak(v),
        prefix + "_a_mps2": _peak(a),
        prefix + "_jerk_mps3": _peak(_delta(a, times)),
    }


def _signed(row, center, axis):
    return (row["pose"][:2] - np.asarray(center[:2])) @ axis


def _axis(points):
    if len(points) < 2:
        return None
    axis = np.array([points[-1][k] - points[-2][k] for k in ("x", "y")], dtype=float)
    length = np.linalg.norm(axis)
    return axis / length if length > 0 else None


def _stops(streams, phases, ref0, true0, axis, end=None):
    """Measure continuing motion after braking and excess travel past each stop target."""
    overshoot, travel = {"ref": [], "fdm": []}, {"ref": [], "fdm": []}
    direction = brake = None
    for i, event in enumerate(phases):
        phase = event["phase"]
        if phase in MOVING:
            start = event["t"]
            direction = 1 if phase == "forward" else -1
            brake = None
        if phase == "braking":
            brake = event["t"]
        if phase != "recheck" or not direction:
            continue
        stop = event["t"]
        refs = _range(streams["reference"], start, stop)
        if not refs:
            continue
        target = direction * _signed(refs[-1], ref0, axis)
        # A vehicle can still creep during recheck. Keep the fixed stop target
        # until the next movement, formal sample job or protective termination.
        through = end or stop
        if i + 1 < len(phases):
            following = phases[i + 1]
            through = min(through, following["t"])
            if following["phase"] in MOVING:
                # The 100 Hz reference may already have started the next step
                # before the next 10 Hz status is available.
                for r in _range(streams["reference"], stop, through):
                    if abs(np.dot(r["velocity"][:2], axis)) > 1e-9:
                        through = math.nextafter(r["t"], -math.inf)
                        break
        for series, field, center in (
            ("ref", "reference", ref0),
            ("fdm", "truth", true0),
        ):
            rows = _range(streams[field], brake if brake else start, through)
            if rows:
                offset = [direction * _signed(r, center, axis) for r in rows]
                if brake:
                    travel[series].append(max(offset) - offset[0])
                overshoot[series].append(max(0.0, max(offset) - target))
    return {
        **{f"{k}_brake_m": max(v, default=None) for k, v in travel.items()},
        **{f"{k}_overshoot_m": max(v, default=None) for k, v in overshoot.items()},
    }


def _sweep(record, phases, axis, arrival, end):
    """Measure the hold/search interval about the original, fixed arrival reference."""
    streams = record.streams
    state = _state(record, arrival)
    if not state or "physical_anchor" not in state:
        return {}
    ref0, true0 = state["reference"], state["physical_anchor"]
    ref = _range(streams["reference"], arrival, end)
    fdm = _range(streams["truth"], arrival, end)
    control = _range(streams["control"], arrival, end)
    if not ref or not fdm:
        return {}
    offsets = [_signed(row, ref0, axis) for row in ref]
    actual = [_signed(row, true0, axis) for row in fdm]
    return dict(
        **dynamics(ref, axis, "ref"),
        **dynamics(fdm, axis, "fdm"),
        **_stops(streams, phases, ref0, true0, axis, end),
        ref_max_m=_peak(offsets),
        fdm_max_m=_peak(actual),
        ref_stop_m=offsets[-1],
        fdm_stop_m=actual[-1],
        ref_step_m=_peak(math.dist(a["pose"][:2], b["pose"][:2]) for a, b in pairwise(ref)),
        ref_z_step_m=_peak(b["pose"][2] - a["pose"][2] for a, b in pairwise(ref)),
        ref_yaw_step_rad=_peak(
            math.remainder(b["pose"][5] - a["pose"][5], 2 * math.pi) for a, b in pairwise(ref)
        ),
        dob_step=_peak(math.dist(a["dob"], b["dob"]) for a, b in pairwise(control)),
        thrust_step=_peak(b["thrust"] - a["thrust"] for a, b in pairwise(control)),
        control_gap_ms=_peak(1e3 * (b["monotonic_s"] - a["monotonic_s"]) for a, b in pairwise(control)),
    )


def score(record, batch):
    """Retain unsuccessful attempts. Missing samples never count as a successful check."""
    m, streams = record.manifest, record.streams
    cfg = load_experiment(m["experiment"])
    metrics = json.loads((record.path / "metrics.json").read_text())
    jobs = metrics["jobs"]
    events = streams["events"]
    legs = [e for e in events if e["stage"] == "leg"]
    points = m["scene"]["waypoints"]
    selected = [i for i, p in enumerate(points) if p.get("tag_id") is not None]
    if cfg["correction"] == "single":
        selected = selected[:1]
    last = selected[-1]
    terminal = next(
        (e["t"] for e in events if e.get("command") == "waypoints" and e.get("final")),
        None,
    )
    # A following turn or step-resume probe is outside the calibration interval.
    next_leg = next((e["t"] for e in legs if e["waypoint"] == last + 1), None)
    terminal = next_leg or terminal
    phases = [e for e in events if e["stage"] == "search" and e["waypoint"] == last]
    directions = [e["phase"] for e in phases if e["phase"] in MOVING]
    gate = m.get("preflight")
    prechecks = [r for r in streams["precheck"] if r["tag_id"] == points[last]["tag_id"] and not r["error"]]
    leg = next((e["t"] for e in legs if e["waypoint"] == last), None)
    status = [
        r
        for r in streams["status"]
        if r["waypoint"] == last and r.get("locked") and terminal and r["t"] <= terminal
    ]
    job = next((j for j in jobs if leg and j["times"]["start"] >= leg), None)
    times = job["times"] if job else {}
    sampling = times.get("start")
    profile = (gate or {}).get("onboard", {})
    names = {j["job"]: j["times"]["start"] for j in jobs}
    accepted = [r for r in streams["results"] if r["valid"]]
    stale = [
        r
        for r in accepted
        if r["source_t"] is None or r["job"] not in names or r["source_t"] < names[r["job"]]
    ]
    data = {
        "trial": batch.get("name", record.path.name),
        "record": record.path.name,
        "result": m["status"],
        "reason": m.get("error"),
        "expected": batch["passed"],
        "controller": m.get("stack", {}).get("controller_sha256", "")[:12],
        "watch": (m.get("stack", {}).get("tag_watch_sha256") or "")[:12],
        "paired": fingerprint(record) if gate else None,
        "seed": m["seed"],
        "camera": m["camera"]["name"],
        "generator": cfg["generator"],
        "tracker": cfg["tracker"],
        "strategy": cfg["strategy"],
        "step_m": cfg["search_step_m"],
        "dwell_s": cfg["search_dwell_s"] if cfg["search_step_m"] else None,
        "v_limit": profile.get("tag_search_speed_mps"),
        "a_limit": profile.get("tag_search_acceleration_mps2"),
        "timeout_s": profile.get("tag_search_timeout_seconds"),
        "max_m": profile.get("tag_search_limit_m"),
        "clearance_m": profile.get("tag_search_forward_clearance_m"),
        "margin_m": profile.get("tag_search_margin_m"),
        "profile": " ".join(
            sorted({f"{r['strategy']}/{r['locked_generator']}/{r['locked_tracker']}" for r in status})
        ),
        # Old logs only include the accepted generator/tracker in the command response.
        "active": " ".join(sorted({f"{r['generator']}/{r['tracker']}" for r in status}))
        or next(
            (
                "/".join(found.groups())
                for e in legs
                if (found := re.search(r"命令生成=(\d+)，跟踪控制=(\d+)", e["detail"]))
            ),
            "",
        ),
        "next_active": " ".join(
            sorted(
                {
                    f"{r['generator']}/{r['tracker']}"
                    for r in streams["status"]
                    if r["waypoint"] == last + 1
                    and r.get("locked")
                    and next_leg
                    and next_leg <= r["t"] < next_leg + 1.0
                }
            )
        ),
        "visited": " ".join(str(e["waypoint"] + 1) for e in legs),
        "progression": [e["waypoint"] for e in legs]
        == list(range(len(points) if m["status"] == "complete" else last + 1)),
        "early": any(r.get("search_phase") == "enroute" and r["calibration"] for r in streams["status"]),
        "stale_samples": len(stale),
        "wrong_id": any(
            r["tag_id"] not in {points[i]["tag_id"] for i in selected} for r in streams["precheck"]
        ),
        "jobs": len(jobs),
        "estimated": sum(j["times"]["estimated"] is not None for j in jobs),
        "applied": sum(j["times"]["active"] is not None for j in jobs),
        "fused": sum(j["times"]["fused"] is not None and j["identity_matched"] is True for j in jobs),
        "formal_seen": bool(job and points[last]["tag_id"] in job["seen"]),
        "formal_samples": job["accepted"] if job else 0,
        "enroute": any(e["seen"] for e in phases),
        "valid_frames": len(prechecks),
        "seen": any(r["visible"] for r in prechecks) if cfg["tag_search"] else None,
        "rechecks": sum(e["phase"] == "recheck" for e in phases),
        "rechecked": bool(sampling and any(e["phase"] == "recheck" for e in phases)) if directions else None,
        "directions": " ".join(directions),
        "reversals": sum(a != b for a, b in pairwise(directions)),
        "controller_max_m": _peak(
            r["offset_m"] for r in status if r["search_phase"] in (*MOVING, "braking", "recheck")
        ),
        "protection_land": bool(
            terminal
            and m["status"] == "failed"
            and any(
                r["autopilot"] == "LAND" and r["armed"] and r["t"] < terminal + 3 for r in streams["status"]
            )
        ),
        "line_used": m.get("line_counts", {}).get("adopted"),
        "line_reacquired": sum(e["stage"] == "line_reacquired" for e in events),
        "blocked": sum(not r["clear"] for r in streams["channel"]),
        "search_checks": sum(r["phase"] in MOVING for r in streams["channel"]),
        "occlusion": sum(r.get("occluded", False) for r in streams["frames"]),
        "fps": metrics["camera"]["effective_hz"],
        "drops": metrics["camera"]["dropped"],
        "max_jitter_ms": _peak(r["jitter_ms"] for r in status),
        "fdm_gaps": m.get("fdm_gaps"),
    }
    data.update(_bounds(data))
    data.update(_image_timing(prechecks, "precheck"))
    data.update(_image_timing(streams["line_image"], "line", "ready_ns"))
    if job:
        frames = (r for r in streams["results"] if r["job"] == job["job"] and r["stage"] == "detection")
        data.update(_image_timing(frames, "formal"))
    if not leg or not terminal:
        return data
    if cfg["strategy"] == "line" and job:
        _, shared, valid, during, overlap = camera_window(
            streams["line"],
            camera_intervals(record),
            times["camera_open"],
            times["release"],
            terminal,
            times.get("next_leg"),
        )
        data["line_shared"] = bool(shared and valid and overlap)
        data["line_during_sampling"] = during
        data["line_during_search"] = sum(
            r["event"] in ("observed", "extension")
            and any(e["phase"] in MOVING and e["t"] <= r["t"] for e in phases)
            and r["t"] < sampling
            for r in streams["line"]
        )
    arrive = next(
        (r["t"] for r in _range(streams["reference"], leg, terminal) if r["calibration"]),
        None,
    )
    if arrive is None:
        return data
    data.update(
        approach_s=arrive - leg,
        elapsed_s=terminal - arrive,
        to_sample_s=sampling - arrive if sampling else None,
    )
    axis = _axis(points[: last + 1])
    if axis is not None:
        path = _range(streams["truth"], leg, terminal)
        end = [points[last][k] for k in ("x", "y")]
        normal = np.array([-axis[1], axis[0]])
        data["cross_m"] = _peak(_signed(r, end, normal) for r in path)
        physical = record.at("truth", arrive, MAX_GAP_S)
        data["arrival_m"] = _signed(physical, end, axis) if physical else None
        data.update(_sweep(record, phases, axis, arrive, sampling or terminal))
        data.update(_bounds(data))
        if sampling:
            stable = _range(streams["truth"], sampling, times.get("active") or terminal)
            data["sampling_v_mps"] = _peak(r["velocity"][:2] @ axis for r in stable)
            data["stable_to_fused_s"] = terminal - sampling if times.get("fused") else None
        moving = next((e["t"] for e in phases if e["phase"] in MOVING), None)
        if moving:
            sweep = _range(streams["truth"], moving, sampling or terminal)
            data["observe_s"] = moving - arrive
            data["search_s"] = (sampling or terminal) - moving
            data.update(dynamics(sweep, axis, "search"))
    if times.get("fused") is not None:
        recover = None if next_leg else motion(record, terminal, terminal + 1.0)
        data.update(
            fusion_s=terminal - times["active"],
            fusion_m=((job["hover"] or {}).get("physical") or {}).get("peak_xy_m"),
            recovery_m=(recover or {}).get("peak_xy_m"),
        )
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("batches", nargs="+", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    rows = [
        score(Recording(path), trial)
        for root in args.batches
        for trial, path in batch_records(root)
    ]
    output = args.output
    output.parent.mkdir(parents=True, exist_ok=True)
    fields = dict.fromkeys(k for r in rows for k in r)
    with output.open("w", encoding="utf-8", newline="") as fd:
        writer = csv.DictWriter(fd, fieldnames=fields, lineterminator="\n")
        writer.writeheader()
        for row in rows:
            writer.writerow({k: round(v, 6) if isinstance(v, float) else v for k, v in row.items()})


if __name__ == "__main__":
    main()
