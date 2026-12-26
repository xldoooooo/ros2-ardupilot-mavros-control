"""Paired repeat evidence for flight_audit. Each completed recording has one vote.

Preserve every run, including failures. Do not pool frames across routes or infer
physical change below either the timing budget or the repeat-to-repeat spread.
"""

import math
from collections import Counter
from statistics import median


def _measurements(run):
    """Return like-for-like observations, keyed by execution, leg and camera request."""
    values = {}

    def add(key, value, budget=None):
        if value is not None and math.isfinite(value):
            resolution = run["resolution"].get(budget) if budget else 0.0
            values[key] = (value, resolution)

    def distribution(prefix, row, budget=None, keys=("median", "p95", "p99", "max")):
        for name in keys:
            add(f"{prefix}.{name}", (row or {}).get(name), budget)

    def errors(prefix, row):
        for name, budget in (("xy_m", "xy_m"), ("z_m", "z_m"), ("yaw_deg", "attitude_deg")):
            if (row or {}).get(name) is not None:
                add(f"{prefix}.{name}", abs(row[name]), budget)

    add("clock.ratio", (run["flight_clock"] or {}).get("ratio"))
    for key in ("controller_period_ms", "tracking_interval_ms", "pose_age_ms", "arrival_ms"):
        distribution(f"control.{key}", run["control"].get(key))
    for key in ("deadline_count_last", "sequence_breaks", "peak_jitter_ms"):
        add(f"control.{key}", run["control"].get(key))
    for key in ("render_ms", "latency_ms", "active_latency_ms", "queue", "archive_depth"):
        distribution(f"downcam.{key}", run["camera"].get(key))
    add("downcam.effective_hz", run["camera"].get("effective_hz"))
    for key in ("downcam_drops", "media_drops", "clearance_m"):
        add(f"outcome.{key}", run["outcome"].get(key), "xyz_m" if key == "clearance_m" else None)
    for stage, metrics in run["localization"].items():
        for key in ("age_ms", "arrival_interval_ms", "observer_delta_ms"):
            distribution(f"{stage}.{key}", metrics.get(key))
    for name, metrics in (run.get("errors") or {}).items():
        for key, budget in (("xy_m", "xy_m"), ("yaw_deg", "attitude_deg")):
            distribution(f"{name}.{key}", metrics.get(key), budget, ("rms", "p95", "max"))
    for i, flight in enumerate(run["dataflash"]["flights"], 1):
        prefix = f"arm.{i}"
        for key in ("visp_interval_ms", "visp_minus_fdm_ms"):
            distribution(f"{prefix}.{key}", flight.get(key))
        for phase in ("accelerate", "brake"):
            for key in ("duration_s", "distance_m"):
                distribution(f"{prefix}.{phase}.{key}", flight["motion"][phase][key])
    for i, execution in enumerate(run["executions"], 1):
        for leg in execution["segments"]:
            prefix = f"execution.{i}.waypoint.{leg['waypoint_index']}"
            errors(prefix + ".endpoint_abs", leg.get("physical_endpoint"))
            add(prefix + ".overshoot_m", leg.get("overshoot_m"), "xyz_m")
            add(prefix + ".nominal_settle_s", leg.get("nominal_settle_s"), "alignment_s")
            add(prefix + ".first_fresh_line_s", leg.get("first_fresh_line_s"), "alignment_s")
            distribution(prefix + ".line_reacquisition_s", leg.get("line_reacquisition_s"), "alignment_s")
            distribution(prefix + ".lateral_abs_m", leg.get("lateral_abs_m"), "xy_m", ("rms", "p95", "max"))
            for source in ("tracking", "ekf"):
                for key, budget in (("xy_m", "xy_m"), ("height_abs_m", "z_m"), ("yaw_abs_deg", "attitude_deg")):
                    distribution(f"{prefix}.{source}.{key}", leg.get(source, {}).get(key), budget,
                                 ("rms", "p95", "max"))
        for capture in run["captures"]:
            if capture["ticket"] == execution["ticket"] and capture["resolved"]:
                name = f"execution.{i}.waypoint.{capture['waypoint_index']}.capture"
                errors(name, capture["error"])
                add(name + ".delay_ms", capture["request_to_exposure_ms"])
    for i, job in enumerate(run["jobs"], 1):
        prefix = f"calibration.{i}.tag.{job['tag_id']}"
        hover = job.get("hover") or {}
        physical = hover.get("physical") or {}
        add(prefix + ".peak_xy_m", physical.get("peak_xy_m"), "xy_m")
        add(prefix + ".peak_yaw_deg", physical.get("peak_yaw_deg"), "attitude_deg")
        add(prefix + ".resume_to_adoption_s", job.get("resume_to_adoption_s"), "alignment_s")
        for phase in ("before", "waiting", "stable"):
            for stream, metrics in (hover.get(phase) or {}).get("errors", {}).items():
                errors(f"{prefix}.{phase}.{stream}", metrics)
    return values


def _group(values, key):
    """Retain the original repeat order. A missing observation cannot act as a zero."""
    rows = [r.get(key, (None, None)) for r in values]
    data = [v for v, _ in rows if v is not None]
    budget = [b for _, b in rows if b is not None]
    return {
        "values": [v for v, _ in rows], "n": len(data),
        "median": median(data) if data else None, "min": min(data, default=None),
        "max": max(data, default=None), "range": max(data) - min(data) if data else None,
        "budget": max(budget) if budget and len(budget) == len(data) else None,
    }


def _contrast(a, b, eligible):
    """Apply comparison._verdict's sum of spreads and both alignment floors to group medians."""
    result = {"baseline": a, "candidate": b, "change": "insufficient"}
    if not eligible:
        result["change"] = "not_comparable"
    elif min(a["n"], b["n"]) >= 2 and a["budget"] is not None and b["budget"] is not None:
        floor = a["range"] + b["range"] + a["budget"] + b["budget"]
        delta = b["median"] - a["median"]
        change = "within_spread_or_resolution"
        if abs(delta) > floor:
            change = "increase" if delta > 0 else "decrease"
        result.update(delta=delta, discrimination=floor, change=change)
    return result


def compare(baseline, candidate):
    """Group only distinct, like-input recordings and expose missing or failed runs."""
    if not baseline:
        raise ValueError("至少需要一个基线记录")
    runs = baseline + candidate
    if len({r["identity"]["started_ns"] for r in runs}) != len(runs):
        raise ValueError("同一记录不能重复计入不同航次")
    keys = baseline[0]["identity"]["inputs"]
    changed = [k for k, v in keys.items() if any(r["identity"]["inputs"].get(k) != v for r in runs)]
    mixed = []
    for label, group in (("baseline", baseline), ("candidate", candidate)):
        hashes = {tuple((r["identity"].get("code") or {}).get(k) for k in ("python_sha256", "graphics_sha256"))
                  for r in group}
        if len(hashes) > 1:
            mixed.append(label)
    failed = [r["identity"]["started_ns"] for r in runs if r["status"] != "complete"]
    eligible = not (changed or failed or mixed)
    before, after = [[_measurements(r) if r["status"] == "complete" else {} for r in group]
                     for group in (baseline, candidate)]
    metrics = {}
    for key in sorted({k for run in before + after for k in run}):
        a, b = _group(before, key), _group(after, key)
        if candidate:
            metrics[key] = _contrast(a, b, eligible and a["n"] == len(before) and b["n"] == len(after))
        else:
            metrics[key] = {"baseline": a}
    return {
        "schema": 1, "baseline": baseline, "candidate": candidate, "input_mismatches": changed,
        "mixed_source_groups": mixed, "failed_runs": failed,
        "method": "按航次中位数配对。两组极差加各组最大分辨率预算作为区分下限。增减只表示方向，不推断原因。",
        "changes": dict(Counter(r["change"] for r in metrics.values() if "change" in r)),
        "metrics": metrics,
    }
