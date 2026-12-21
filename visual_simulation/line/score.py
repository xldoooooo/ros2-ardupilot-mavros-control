"""Offline, signed FDM cross-track and continuity scores. Never imported by the input adapter."""

from __future__ import annotations

import itertools
import json

import numpy as np

from ..recording import Recording

RECOVERY_S = 0.4  # One short-line crossing at the specified usable field of view.
POSITION = ("rms_m", "max_m", "endpoint_m")
DYNAMICS = ("speed_m_s", "accel_m_s2", "dv10_m_s", "da10_m_s2")
KEYS = POSITION + DYNAMICS


def norm(vectors):
    return np.linalg.norm(vectors, axis=1)


def motion(rows):
    """Differentiate measured ENU velocity in FDM time, without crossing gaps."""
    t = np.array([r["t"] for r in rows])
    source = np.array([r["source_s"] for r in rows])
    xy = np.array([r["pose"][:2] for r in rows])
    yaw = np.unwrap([r["pose"][5] for r in rows])
    v = np.array([r["velocity"][:2] for r in rows])
    dt = np.diff(source)
    ok = (dt > 0.0) & (dt < 0.020)
    a = np.full_like(v, np.nan, dtype=float)
    a[1:][ok] = np.diff(v, axis=0)[ok] / dt[ok, None]
    j = np.full(len(t), np.nan)
    j[1:][ok] = norm(np.diff(a, axis=0))[ok] / dt[ok]
    # Measure increments over four actual FDM samples, not four callback arrivals.
    dv, da = np.full(len(t), np.nan), np.full(len(t), np.nan)
    valid = np.abs(source[4:] - source[:-4] - 0.010) < 0.001
    dv[4:][valid] = norm(v[4:] - v[:-4])[valid]
    da[4:][valid] = norm(a[4:] - a[:-4])[valid]
    return {
        "t": t,
        "xy": xy,
        "yaw": yaw,
        "vel": v,
        "acc": a,
        "speed_m_s": norm(v),
        "accel_m_s2": norm(a),
        "dv10_m_s": dv,
        "da10_m_s2": da,
        "jerk": j,
        "step": float(np.median(dt[ok])),
    }


def coverage(frames, t):
    """Use only captured camera labels for scoring, independent of detection success."""
    labels = np.full(len(t), "unknown", dtype="<U9")
    if not frames:
        return labels
    times = np.array([r["t"] for r in frames])
    indices = np.searchsorted(times, t, side="right") - 1
    kinds, recovery_ends = [], []
    seen, prior = False, False
    until = -np.inf
    for frame in frames:
        ann = frame["annotations"]
        if not ann.get("valid"):
            kinds.append("unknown")
            recovery_ends.append(-np.inf)
            continue
        visible = bool(ann["lines"])
        if visible and seen and not prior:
            until = frame["t"] + RECOVERY_S
        if visible:
            seen = True
        kinds.append("visible" if visible else "gap")
        recovery_ends.append(until)
        prior = visible
    ttl = np.array([2.0 / r["fps"] for r in frames])
    good = (indices >= 0) & (t - times[indices] < ttl[indices])
    labels[good] = np.asarray(kinds)[indices[good]]
    # A late image must not extend a 400 ms window by one camera period.
    labels[(labels == "visible") & (t < np.asarray(recovery_ends)[indices])] = "recovery"
    return labels


def legs(record, jobs, data):
    """Use immutable mission waypoints. Omit approach to W0 and simultaneous calibration holds."""
    points = np.array([[p["x"], p["y"]] for p in record.manifest["scene"]["waypoints"]], dtype=float)
    events = [
        e
        for e in record.streams["events"]
        if e["stage"] == "leg" or (e.get("command") == "waypoints" and e.get("final"))
    ]
    starts = [j["times"]["start"] for j in jobs if j["times"].get("start") is not None]
    which = np.zeros(len(data["t"]), dtype=int)
    lateral = np.full(len(which), np.nan)
    progress = np.full(len(which), np.nan)
    for entry, following in itertools.pairwise(events):
        i = entry.get("waypoint")
        if entry["stage"] != "leg" or not i or not 0 < i < len(points):
            continue
        lo, hi = entry["t"], following["t"]
        hi = min([hi] + [start for start in starts if lo < start < hi])
        axis = points[i] - points[i - 1]
        length = np.linalg.norm(axis)
        if length < 0.02:
            continue
        axis /= length
        idx = (data["t"] >= lo) & (data["t"] < hi)
        which[idx] = i
        shift = data["xy"][idx] - points[i - 1]
        lateral[idx] = shift @ [-axis[1], axis[0]]
        progress[idx] = (shift @ axis) / length
    return which, lateral, progress


def stats(data, mask):
    """Return no numerical verdict for an empty or missing interval."""
    if not np.any(mask):
        return {}
    x = data["lateral"][mask]
    result = {"samples": len(x), "rms_m": float(np.sqrt(np.mean(x * x))), "max_m": float(max(abs(x)))}
    for key in DYNAMICS:
        values = data[key][mask]
        if np.isfinite(values).any():
            result[key] = float(np.nanmax(values))
    return result


def resolution(summary, data, mask):
    """Propagate timing resolution and SITL slave velocity quantization into dynamic metrics."""
    r = summary["resolution"]
    dt = r["alignment_s"]
    speed = float(np.nanmax(data["accel_m_s2"][mask])) * dt + 2.0e-6
    accel = float(np.nanmax(data["jerk"][mask])) * dt + 4.0e-6 / data["step"]
    return dict.fromkeys(POSITION, r["xy_m"]) | {
        "speed_m_s": speed,
        "accel_m_s2": accel,
        "dv10_m_s": 2 * speed,
        "da10_m_s2": 2 * accel,
    }


def evaluate(path, *, keep=False):
    """Score all legs and disjoint visibility groups of a recorded SITL mission."""
    record = path if isinstance(path, Recording) else Recording(path)
    summary = json.loads((record.path / "metrics.json").read_text())
    outcome = dict(
        name=record.path.name,
        status=summary["status"],
        jobs=len(summary.get("jobs", [])),
        strategy=record.manifest["experiment"].get("strategy", "straight"),
        correction=record.manifest["experiment"]["correction"],
        camera_drops=summary["camera"]["dropped"],
        **record.manifest.get("line_counts", {}),
    )
    if len(record.streams["truth"]) < 6 or not summary.get("resolution"):
        return (outcome, record, None) if keep else outcome
    data = motion(record.streams["truth"])
    data["leg"], data["lateral"], data["progress"] = legs(record, summary["jobs"], data)
    data["coverage"] = coverage(record.streams["frames"], data["t"])
    mask = data["leg"] > 0
    if not np.any(mask):
        return (outcome, record, None) if keep else outcome
    groups = {"all": stats(data, mask)}
    for group in ("visible", "gap", "recovery", "unknown"):
        groups[group] = stats(data, mask & (data["coverage"] == group))
    for leg in np.unique(data["leg"][mask]):
        groups[f"leg_{leg}"] = stats(data, data["leg"] == leg)
    if summary["status"] == "complete" and summary["waypoints"]:
        groups["all"]["endpoint_m"] = summary["waypoints"][-1]["truth"]["xy_m"]
    outcome.update(groups=groups, resolution=resolution(summary, data, mask))
    if keep:
        return outcome, record, data
    return outcome
