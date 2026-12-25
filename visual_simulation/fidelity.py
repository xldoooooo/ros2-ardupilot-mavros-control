"""Compare independent complete DataFlash sorties without treating the EKF as ground truth.

Relative climb crossings and whole-sortie distributions describe closed-loop
responses. No controller parameters or aircraft profiles are written.
"""

import argparse
import math
from bisect import bisect_right
from itertools import pairwise
from pathlib import Path

import numpy as np

from .flight import read_flights
from .metrics import stats
from .recording import sha256, write_json

# Common horizontal response band, based on the 1 m/s straight profile and
# 0.15 m/s arrival tolerance. These are analysis levels, not a landing test.
LOW_MPS, HIGH_MPS = 0.15, 0.85
VISP_PERIOD_MS = 25.0  # Current vision_rate_hz is 40. Historical inputs may differ.
# Trapezoid profile in the simulation control snapshot, not historical commands.
PROFILE_MPS2 = {"accelerate": 0.35, "brake": 0.40}


def _crossing(times, speeds, index, level):
    """Interpolate only inside an adjacent pair known to bracket the level."""
    fraction = (level - speeds[index]) / (speeds[index + 1] - speeds[index])
    return times[index] + fraction * (times[index + 1] - times[index])


def transitions(flight, times, speeds):
    """Measure complete speed traversals on a continuous primary EKF segment."""
    modes = sorted(t for t, kind, _ in flight.events if kind == "mode")
    # Split when even one entire sample appears absent at the observed log rate.
    rows = flight.ekf
    max_step = 2 * np.median(np.diff([r["source_us"] for r in rows]))
    events, breaks = [], 0
    start = previous = segment = None
    for i, (row, speed) in enumerate(zip(rows, speeds)):
        current = (row["lane"], bisect_right(modes, row["source_us"]))
        if i and (current != segment or row["source_us"] - rows[i - 1]["source_us"] >= max_step):
            start = previous = None
            breaks += 1
        segment = current
        if LOW_MPS < speed < HIGH_MPS:
            continue
        boundary = LOW_MPS if speed <= LOW_MPS else HIGH_MPS
        if start is not None and previous != boundary:
            # Last sample in the starting zone to first in the opposite zone.
            # Integrate speed, not pose jumps introduced by a coordinate update.
            enter = _crossing(times, speeds, start, previous)
            leave = _crossing(times, speeds, i - 1, boundary)
            t = np.r_[enter, times[start + 1 : i], leave]
            v = np.r_[previous, speeds[start + 1 : i], boundary]
            length = np.sum(np.diff(t) * (v[1:] + v[:-1]) / 2)
            events.append({
                "phase": "brake" if boundary == LOW_MPS else "accelerate",
                "start_s": float(enter), "end_s": float(leave),
                "duration_s": float(leave - enter), "distance_m": float(length),
                "duration_bracket_s": [
                    float(max(0, times[i - 1] - times[start + 1])), float(times[i] - times[start])
                ],
                "bracket_delta_xy_m": [row["pose"][j] - rows[start]["pose"][j] for j in (0, 1)],
                "samples": i - start + 1,
            })
        start, previous = i, boundary
    summary = {"events": events, "segment_breaks": breaks}
    for phase in ("accelerate", "brake"):
        selected = [event for event in events if event["phase"] == phase]
        summary[phase] = {key: stats(event[key] for event in selected)
                          for key in ("duration_s", "distance_m")}
    return summary


def visp_timing(flight):
    """Compare adjacent time increments on each clock, never their absolute offset."""
    intervals = []
    for a, b in pairwise(flight.extnav):
        if not a["valid"] or not b["valid"]:
            continue
        local = (b["source_us"] - a["source_us"]) / 1000
        remote = None
        if a.get("remote_us") and b.get("remote_us"):
            remote = (b["remote_us"] - a["remote_us"]) / 1000
        intervals.append({
            "end_s": (b["source_us"] - flight.start_us) / 1e6,
            "interval_ms": local, "remote_interval_ms": remote,
            "step_xy_m": math.dist(a["pose"][:2], b["pose"][:2]),
        })
    remote_steps = [r["remote_interval_ms"] for r in intervals if r["remote_interval_ms"] is not None]
    resets = [r.get("reset") for r in flight.extnav if r.get("reset") is not None]
    return {
        "valid_adjacent": len(intervals),
        "local_nonincreasing": sum(r["interval_ms"] <= 0 for r in intervals) if intervals else None,
        "remote_interval_ms": stats(remote_steps),
        "remote_nonincreasing": sum(v <= 0 for v in remote_steps) if remote_steps else None,
        "reset_values": sorted(set(resets)),
        "abs_interval_difference_ms": stats(
            abs(r["interval_ms"] - r["remote_interval_ms"]) for r in intervals
            if r["remote_interval_ms"] and r["remote_interval_ms"] > 0 and r["interval_ms"] > 0
        ),
        "over_two_periods": sum(r["interval_ms"] > 2 * VISP_PERIOD_MS for r in intervals)
        if intervals else None,
        "step_xy_m": stats(r["step_xy_m"] for r in intervals),
        "longest_interval": max(intervals, key=lambda r: r["interval_ms"], default=None),
        "largest_xy_step": max(intervals, key=lambda r: r["step_xy_m"], default=None),
    }


def _holdout(rows):
    """Compare the nominal trapezoid to frozen reference medians on held-out traversals."""
    reference = [r["motion"] for r in rows if r["split"] == "reference"]
    held = [r["motion"] for r in rows if r["split"] == "validation"]
    scores = {}
    for phase, rate in PROFILE_MPS2.items():
        seconds = (HIGH_MPS - LOW_MPS) / rate
        nominal = {"duration_s": seconds, "distance_m": seconds * (HIGH_MPS + LOW_MPS) / 2}
        scores[phase] = {}
        for key, value in nominal.items():
            # Give each reference sortie one vote regardless of route length.
            baseline = stats(m[phase][key]["median"] for m in reference if m[phase][key])
            target = baseline["median"] if baseline else None
            observed = [e[key] for m in held for e in m["events"] if e["phase"] == phase]
            scores[phase][key] = {
                "profile": value, "reference_median": target,
                "profile_abs_error": stats(abs(x - value) for x in observed),
                "reference_abs_error": stats(abs(x - target) for x in observed) if baseline else None,
            }
    return scores


def describe(flight):
    """Use logged primary-lane estimates, keeping their actual sample times."""
    if not flight.end_us or len(flight.ekf) < 2:
        raise ValueError("航次缺少停桨或主 EKF 记录")
    rows = flight.ekf
    origin = rows[0]["pose"]
    t = np.array([(r["source_us"] - flight.start_us) / 1e6 for r in rows])
    z = np.array([r["pose"][2] - origin[2] for r in rows])
    # First observed crossings, no extrapolation over missing samples.
    crossings = [
        next((float(moment) for moment, height in zip(t, z) if height >= level), None)
        for level in (0.1, 0.5, 0.9)
    ]
    rise = [end - crossings[0] if end is not None else None for end in crossings[1:]]
    visp = [r["source_us"] for r in flight.extnav if r["valid"]]
    speeds = np.array([math.hypot(*r["velocity"][:2]) for r in rows])
    return dict(
        flight.summary(),
        rise_10_to_50_cm_s=rise[0],
        rise_10_to_90_cm_s=rise[1],
        ekf_interval_ms=stats(np.diff(t) * 1000),
        visp_interval_ms=stats(np.diff(visp) / 1000),
        visp_invalid=len(flight.extnav) - len(visp),
        visp_timing=visp_timing(flight),
        motion=transitions(flight, t, speeds),
        lane_changes=sum(e[1] == "lane" for e in flight.events),
        speed_xy_m_s=stats(speeds),
        speed_z_m_s=stats(abs(r["velocity"][2]) for r in rows),
        tilt_deg=stats(
            math.degrees(math.acos(math.cos(r["pose"][3]) * math.cos(r["pose"][4]))) for r in rows
        ),
    )


def review(reference, validation, simulation):
    """Keep fitted and held-out flights separate even when a file was renamed or copied."""
    logs, seen, rows = {}, set(), []
    for split, group in (("reference", reference), ("validation", validation), ("simulation", simulation)):
        for spec in group:
            name, _, index = spec.rpartition("#")
            if not name or not index.isdecimal() or int(index) < 1:
                raise ValueError("航次应为 file.BIN#1，编号从 1 开始")
            path = Path(name).expanduser().resolve()
            if path not in logs:
                logs[path] = read_flights(path), sha256(path)
            flights, digest = logs[path]
            number = int(index)
            if number > len(flights):
                raise ValueError(f"没有航次 {spec}")
            if (digest, number) in seen:
                raise ValueError(f"不能复用同一航次 {spec}")
            seen.add((digest, number))
            rows.append(
                dict(
                    split=split, file=path.name, sha256=digest, number=number, **describe(flights[number - 1])
                )
            )
    return {
        "scope": "closed-loop EKF responses and logged VISP observations only",
        "speed_band_m_s": [LOW_MPS, HIGH_MPS],
        "nominal_visp_period_ms": VISP_PERIOD_MS,
        "sorties": rows,
        "holdout": _holdout(rows),
        "independent_truth": False,
        "parameter_change": None,
        "improvement": None,
    }


def main():
    """Require an explicit whole-flight split and a fresh destination."""
    parser = argparse.ArgumentParser(description=__doc__)
    for label in ("reference", "validation", "simulation"):
        parser.add_argument("--" + label, required=True, nargs="+", metavar="FILE.BIN#N")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("请指定新的输出路径")
    result = review(args.reference, args.validation, args.simulation)
    write_json(args.output, result)
    for r in result["sorties"]:
        print(
            f"{r['split']} {r['file']}#{r['number']} · 10–50 cm {r['rise_10_to_50_cm_s']} s"
            f" · Vxy P95 {r['speed_xy_m_s']['p95']:.3f} m/s · 倾角 P95 {r['tilt_deg']['p95']:.2f}°"
        )


if __name__ == "__main__":
    main()
