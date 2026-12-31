"""Headless comparison of immutable recordings, with optional diagnostic plots."""

from __future__ import annotations

import csv
import hashlib
import json
import sys
from collections import defaultdict
from copy import deepcopy
from math import degrees, hypot
from pathlib import Path

import numpy as np

from .metrics import TRACKS, evaluate
from .phases import motion
from .recording import Recording, write_json

COLORS = {"truth": "#088467", "raw": "#c9760a", "extnav": "#167bc8", "ekf": "#9246c2", "reference": "#db4361"}
NAMES = {"truth": "动力学真值", "raw": "Odin raw", "extnav": "extnav", "ekf": "EKF", "reference": "控制参考"}


def _fingerprint(manifest):
    """Group reruns by effective inputs, independent of snapshot and texture locations."""
    # A replay loads calibration.yaml even when the original used the default lens.
    experiment = dict(manifest["experiment"], calibration=manifest["calibration"])
    scene = deepcopy(manifest["scene"])
    assets = manifest.get("assets", {})
    for layer in [scene["background"], *scene["tags"]]:
        for key in ("texture", "editable_texture"):
            if layer.get(key) in assets:
                layer[key] = assets[layer[key]]
    values = [manifest["mode"], scene, manifest["camera"], experiment, manifest["seed"]]
    if flight := manifest.get("flight"):
        # Preserve historical fingerprints. An EV segment never equals a same-number ARM interval.
        identity = ["EV", flight["segment"]] if "segment" in flight else flight["number"]
        values.extend([flight["sha256"], identity])
    return hashlib.sha256(json.dumps(values, sort_keys=True).encode()).hexdigest()


def _row(record, summary):
    m = record.manifest
    last = (summary.get("waypoints") or [{}])[-1]
    row = {
        "name": record.path.name,
        "mode": m["mode"],
        "scene": m["scene"]["name"],
        "seed": m["seed"],
        "correction": m["experiment"]["correction"],
        "status": summary["status"],
        "frames": summary["camera"]["frames"],
        "drops": summary["camera"]["dropped"],
        "fps": summary["camera"]["effective_hz"],
        "jobs": len(summary.get("jobs", ())),
        "fused": sum(j["times"]["fused"] is not None for j in summary.get("jobs", ())),
    }
    for name in ("local", "extnav", "ekf"):
        for field, stats in summary["errors"][name].items():
            row[name + "_" + field + "_rms"] = (stats or {}).get("rms")
    resolution = summary.get("resolution") or {}
    row.update(
        xy_budget_m=resolution.get("xy_m"),
        angle_budget_deg=resolution.get("attitude_deg"),
        approach_xy_m=(last.get("approach_truth") or {}).get("xy_m") if row["status"] == "complete" else None,
        endpoint_xy_m=last.get("truth", {}).get("xy_m") if row["status"] == "complete" else None,
    )
    return row


def _verdict(rows, groups, routes):
    """Treat sub-resolution changes and repeat-to-repeat spread as inconclusive."""
    for key, budget, unit, prefix, label in (
        ("endpoint_xy_m", "xy_budget_m", "m", "", "终点误差"),
        ("hold_peak_xy_m", "xy_budget_m", "m", "hold_xy_", "悬停峰值位移"),
        ("hold_peak_yaw_deg", "angle_budget_deg", "deg", "hold_yaw_", "悬停航向变化"),
    ):
        repeated = defaultdict(list)
        for row, group in zip(rows, groups, strict=True):
            if row.get(key) is not None:
                repeated[group].append(row[key])
        a = rows[0]
        for row, group, route in zip(rows, groups, routes, strict=True):
            verdict = prefix + "judgement"
            delta = prefix + "delta_" + unit if prefix else "delta_endpoint_m"
            threshold = prefix + "discrimination_" + unit
            row[delta], row[threshold], row[verdict] = None, None, "无法判定"
            if (
                a.get(key) is None
                or row.get(key) is None
                or not row.get(budget)
                or not a.get(budget)
                or route != routes[0]
            ):
                continue
            spread = sum(max(repeated[g]) - min(repeated[g]) for g in (groups[0], group))
            floor = a[budget] + row[budget] + spread
            diff = row[key] - a[key]
            row[delta], row[threshold] = diff, floor
            if abs(diff) > floor:
                row[verdict] = label + ("减小" if diff < 0 else "增大")


def _plot_inputs(record, anchor, end):
    """Select only the first hold and transition. Use source time, no geometry shortcuts."""
    curves = {}
    for name in TRACKS:
        points = []
        for r in record.streams.get(name, []):
            delta = r["t"] - anchor
            if not -0.7 <= delta <= end + 0.35:
                continue
            if points and delta - points[-1][0] > 0.060:
                points.append((delta, *[np.nan] * 6))
            if not r.get("valid", True):
                points.append((delta, *[np.nan] * 6))
                continue
            p = r["pose"]
            points.append(
                (
                    delta,
                    p[0],
                    p[1],
                    degrees(p[5]),
                    degrees(p[3]),
                    degrees(p[4]),
                    hypot(*r["velocity"][:2]) if "velocity" in r else np.nan,
                )
            )
        if points:
            curves[name] = np.array(points)
    return curves


def _hold(record, metrics, example):
    """Use a calibrated run's actual start delay and dwell for matched no-Tag holds."""
    jobs = metrics.get("jobs", [])
    if jobs and jobs[0]["times"]["active"] is not None:
        first = jobs[0]
        anchor = first["times"]["active"]
        duration = ((first["hover"] or {}).get("physical") or {}).get("duration_s")
        if duration is None:
            return None
        delay = anchor - first["times"]["start"]
    elif metrics.get("baseline_hold") and example:
        duration, delay = example["duration_s"], example["delay_s"]
        anchor = metrics["baseline_hold"]["start"] + delay
        if anchor + duration > metrics["baseline_hold"]["end"]:
            return None
    else:
        return None
    physical = motion(record, anchor, anchor + duration)
    if not physical:
        return None
    return {
        "anchor": anchor,
        "duration_s": duration,
        "delay_s": delay,
        "motion": physical,
        "samples": _plot_inputs(record, anchor, duration),
    }


def compare(paths, output):
    """Compute the same metrics as the workbench. Batch size does not scale resident RAM."""
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    summaries, rows, groups, routes, holds = [], [], [], [], []
    for path in paths:
        record = Recording(path)
        summary = evaluate(record)
        summaries.append(summary)
        rows.append(_row(record, summary))
        groups.append(_fingerprint(record.manifest))
        routes.append(
            [[w["x"], w["y"], w["z"], w.get("yaw_deg", 0)] for w in record.manifest["scene"]["waypoints"]]
        )
        holds.append(_hold(record, summary, None))
        del record
    if not rows:
        raise ValueError("至少需要一份实验记录")
    example = next((h for h in holds if h), None)
    for i, summary in enumerate(summaries):
        if example and summary.get("baseline_hold"):
            holds[i] = _hold(Recording(paths[i]), summary, example)
        hold = holds[i]
        physical = (hold or {}).get("motion") or {}
        for key in ("duration_s", "peak_xy_m", "peak_speed_m_s", "peak_yaw_deg", "peak_ekf_tilt_error_deg"):
            rows[i]["hold_" + key] = physical.get(key)
    _verdict(rows, groups, routes)
    with (output / "comparison.csv").open("w", encoding="utf-8-sig", newline="") as fp:
        writer = csv.DictWriter(fp, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    write_json(output / "comparison.json", {"rows": rows, "metrics": summaries})
    try:
        from .plots import draw
    except ImportError as exc:
        print(f"未生成对照图，可安装 matplotlib。数值结果已写入 {output} · {exc}", file=sys.stderr)
    else:
        draw(output, rows, summaries, holds, example)
    print(f"已比较 {len(rows)} 份记录 · {output}")


def hold_series(hold):
    """Relative true displacement and speed during the observed hold, in m and m/s."""
    t, x, y, _, _, _, speed = hold["samples"]["truth"].T
    use = (t >= 0) & (t <= hold["duration_s"])
    first = np.flatnonzero(use)[0]
    return t[use], np.hypot(x[use] - x[first], y[use] - y[first]), speed[use]
