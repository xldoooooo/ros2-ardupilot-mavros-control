"""Pair isolated straight and line recordings. Calibrate thresholds only on repeated straight runs."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np
import yaml

from ..comparison import _fingerprint
from ..recording import Recording, batch_records
from .audit import camera_intervals, camera_window, handovers, inspect
from .score import KEYS, evaluate


def profile(manifest):
    """Reject comparisons that change any input except the chosen strategy and worker failure."""
    experiment = {
        k: v for k, v in manifest["experiment"].items() if k not in ("strategy", "line_exit_after_s")
    }
    # Compare the effective vehicle configuration and executable contents. Process IDs,
    # endpoints assigned by DDS and log directories differ on each fresh start.
    gate = manifest.get("preflight", {})
    experiment["vehicle"] = {
        "defaults": manifest.get("stack", {}).get("defaults_sha256"),
        "executables": {k: v["sha256"] for k, v in gate.get("sources", {}).items()},
        **{k: gate.get(k) for k in ("offset", "installation_rad", "onboard", "parameters", "origin")},
    }
    return _fingerprint({**manifest, "experiment": experiment})


def stream_timing(streams, started_ns, start, end):
    """Compare source clocks and wall-clock delivery for the same recorded flight interval."""
    result = {}
    for stream in ("reference", "ekf", "corrected", "raw"):
        rows = [r for r in streams.get(stream, ()) if start <= r["t"] <= end]
        gaps = np.diff([row["t"] for row in rows])
        result[stream + "_gap_max_ms"] = float(gaps.max() * 1.0e3) if len(gaps) else None
        # The simulator timestamps raw at publication. For ROS topics the timestamp
        # belongs to the observer callback, which can itself be delayed.
        prefix = "raw_publish" if stream == "raw" else stream + "_arrival"
        delivered = [r for r in rows if "arrival_ns" in r and r.get("valid", True)]
        if len(delivered) < 2:
            continue
        times = np.sort(np.array([r["arrival_ns"] for r in delivered], dtype=np.int64))
        intervals = np.diff(times)
        i = int(np.argmax(intervals))
        result[prefix + "_gap_max_ms"] = float(intervals[i] * 1.0e-6)
        result[prefix + "_gap_start_s"] = float((times[i] - started_ns) * 1.0e-9)
        if stream == "raw":
            delays = np.array([r["arrival_ns"] - r["stamp_ns"] for r in delivered]) * 1.0e-6
            result["raw_publish_delay_p99_ms"] = float(np.percentile(delays, 99))
            result["raw_publish_delay_max_ms"] = float(delays.max())
    return result


def trial(path):
    """Keep only compact audit results and a plot trace after processing a large recording."""
    rec = Recording(path)
    result, _, data = evaluate(rec, keep=True)
    manifest = rec.manifest
    gate = manifest.get("preflight", {})
    result["profile"] = profile(manifest)
    result["isolated"] = bool(
        gate.get("domain") == 231
        and gate.get("discovery") == "LOCALHOST"
        and gate.get("devices") == ["lo"]
        and gate.get("fcu_url") == "tcp://127.0.0.1:5762"
        and all(gate.get(k) is False for k in ("upstream", "media", "simulation_calibration", "valid"))
        and gate.get("revision") == 0
        and (
            gate.get("window_size") == 0
            or (result["correction"] == "off" and gate.get("window_size") is None)
        )
    )
    result["fdm_gaps"] = manifest.get("fdm_gaps")
    stack = manifest.get("stack", {})
    result["stack_revision"] = stack.get("revision")
    result["tag_node_sha256"] = stack.get("node_sha256")
    result["controller_sha256"] = gate.get("sources", {}).get("onboard", {}).get("sha256")
    if "groups" not in result or result["status"] != "complete":
        return result
    jobs = json.loads((rec.path / "metrics.json").read_text())["jobs"]
    audit = inspect(rec, jobs)
    result["handovers"], result["windows"] = handovers(rec, jobs, data)
    result["audit"] = audit
    legs = data["leg"]
    start, end = data["t"][legs > 0][[0, -1]]
    result.update(stream_timing(rec.streams, manifest["started_ns"], start, end))
    traces = []
    for i in np.unique(legs[legs > 0]):
        idx = np.flatnonzero(legs == i)[::20]  # 20 Hz plot samples. Metrics use full-rate positions.
        for j in idx:
            traces.append(
                [
                    int(i),
                    data["coverage"][j],
                    *[
                        round(x, 6)
                        for x in (data["t"][j], data["progress"][j], *data["xy"][j], data["lateral"][j])
                    ],
                ]
            )
    result["trajectory"] = traces
    intended = sum(p.get("tag_id") is not None for p in manifest["scene"]["waypoints"])
    expected = {"multi": intended, "single": 1, "off": 0}[result["correction"]]
    result["verified"] = bool(
        result["isolated"]
        and result["controller_sha256"]
        and stack.get("controller_sha256", result["controller_sha256"]) == result["controller_sha256"]
        and result["fdm_gaps"] == 0
        and not audit["issues"]
        and len(jobs) == expected
        and all(h["verified"] for h in result["handovers"])
    )
    return result


def ranges(rows, mode, group):
    """Full spread for a fixed Tag condition, without looking at candidate scores."""
    repeated = [r for r in rows if r["correction"] == mode]
    if len(repeated) < 3 or any(r["status"] != "complete" or r["strategy"] != "straight" for r in repeated):
        raise ValueError("每种 Tag 条件都需要三次以上已完成的直线基准")
    result = {}
    for key in KEYS:
        values = [r["groups"].get(group, {}).get(key) for r in repeated]
        if None not in values:
            result[key] = max(values) - min(values)
    return result


def compare(baseline, candidate, repeats):
    """Use both position budgets plus the two prior ranges. Keep every local exceedance."""
    if (
        baseline["profile"] != candidate["profile"]
        or any(baseline.get(key) != candidate.get(key) for key in ("controller_sha256", "tag_node_sha256"))
        or baseline["strategy"] != "straight"
        or candidate["strategy"] not in ("line", "line_no_camera")
    ):
        raise ValueError("策略、输入或控制与校准程序不符合配对条件")
    if any(r.get("status") != "complete" or not r.get("verified") for r in (baseline, candidate)):
        return {"all": {"verdict": "无法判定"}}
    comparison = {}
    for group in dict.fromkeys([*baseline["groups"], *candidate["groups"]]):
        a = baseline["groups"].get(group, {})
        b = candidate["groups"].get(group, {})
        if not a and not b:
            continue
        result = {"straight_n": a.get("samples"), "line_n": b.get("samples")}
        gain, loss = [], []
        spreads = [ranges(r, baseline["correction"], group) for r in repeats]
        for key in KEYS:
            # Preserve measured values even when the other run has no such interval.
            if key in a:
                result[key + "_straight"] = a[key]
            if key in b:
                result[key + "_line"] = b[key]
            if key not in a or key not in b or any(key not in s for s in spreads):
                continue
            delta = b[key] - a[key]
            limit = sum(item["resolution"][key] for item in (baseline, candidate)) + sum(
                s[key] for s in spreads
            )
            result[key + "_limit"] = limit
            if delta > limit:
                loss.append(key)
            elif delta < -limit:
                gain.append(key)
        valid = all(key + "_limit" in result for key in KEYS if key != "endpoint_m" or group == "all")
        verdict = "退化" if loss else "无法判定" if not valid else "改善" if gain else "等价"
        comparison[group] = {"verdict": verdict, "gain": " ".join(gain), "loss": " ".join(loss), **result}
    return comparison


def save(path, rows):
    """Write consistent, compact measurement tables. Missing measurements stay blank."""
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(
            stream, fieldnames=dict.fromkeys(k for r in rows for k in r), lineterminator="\n"
        )
        writer.writeheader()
        for row in rows:
            writer.writerow({k: f"{v:.9g}" if isinstance(v, float) else v for k, v in row.items()})


def fault_check(path, item):
    """Corroborate a single-Tag fault outcome with actual camera and controller lifetimes."""
    record = Recording(path)
    events = record.streams["line"]
    owners = camera_intervals(record)
    jobs = json.loads((record.path / "metrics.json").read_text()).get("jobs", [])
    times = jobs[0]["times"] if len(jobs) == 1 else {}
    stamps = {r["event"]: r["t"] for r in events}
    resume = stamps.get("resume")
    opened, closed = times.get("camera_open"), times.get("release")
    fused = stamps.get("fused")
    complete = item["status"] == "complete"
    prior, shared, valid, during, overlap = camera_window(events, owners, opened, closed, fused, resume)
    incoming = sum(r["event"] == "observed" and r["t"] < prior.get("t", 0.) for r in events)
    progress = bool(times.get("next_leg")) == complete
    if complete:
        progress = (
            progress
            and times.get("final_sample")
            and closed
            and fused
            and resume
            and closed <= fused <= resume
        )
    else:
        progress = progress and not fused and not resume
    verified = bool(
        item["passed"]
        and owners and valid and (not shared or overlap)
        and progress
        and "stop" in stamps
        and not during
        and (incoming or item["name"] == "tag-no-image")
    )
    return {
        "case": item["name"],
        "status": item["status"],
        "result": item["error"],
        "verified": verified,
        "observed_before": incoming,
        "line_release_s": None if shared else prior.get("t"),
        "tag_open_s": opened,
        "tag_close_s": closed,
        "ack_s": times.get("ack"),
        "final_sample_s": times.get("final_sample"),
        "fused_s": fused,
        "resume_s": resume,
        "next_leg_s": times.get("next_leg"),
        "exclusive": not shared and valid,
        "shared": shared,
        "decisions_in_hold": during,
        **item["evidence"],
    }


def report(pairs, repeats, output):
    """Separate overall flight, spatial groups, sensor accuracy and physical handover data."""
    output.mkdir(exist_ok=True, parents=True)
    totals, regions, evidence, windows, handoffs, tracks = [], [], [], [], [], []
    for name, (a, b) in pairs.items():
        for result in (a, b):
            identity = {"case": name, "strategy": result["strategy"]}
            audit = result.get("audit", {})
            evidence.append(
                {
                    **identity,
                    **{k: v for k, v in result.items() if not isinstance(v, (list, dict))},
                    **{k: v for k, v in audit.items() if k != "decisions"},
                    **audit.get("decisions", {}),
                }
            )
            handoffs.extend({**identity, **job} for job in result.get("handovers", ()))
            windows.extend({**identity, **row} for row in result.get("windows", ()))
            for leg, view, t, progress, x, y, distance in result.get("trajectory", ()):
                tracks.append(
                    {
                        **identity,
                        "leg": leg,
                        "coverage": view,
                        "t": t,
                        "progress": progress,
                        "x_m": x,
                        "y_m": y,
                        "cross_track_m": distance,
                    }
                )
        groups = compare(a, b, repeats)
        overall = groups.pop("all")
        local = [k + ":" + v["loss"] for k, v in groups.items() if v["verdict"] == "退化"]
        unpaired = [k for k, v in groups.items() if v["verdict"] == "无法判定"]
        route = overall.pop("verdict")
        verdict = "退化" if local or route == "退化" else "无法判定" if unpaired else route
        totals.append(
            {
                "case": name,
                "verdict": verdict,
                "route": route,
                "local_losses": " | ".join(local),
                "unpaired": " ".join(unpaired),
                **overall,
            }
        )
        regions.extend({"case": name, "group": k, **v} for k, v in groups.items())
        print(name, verdict, overall.get("loss", ""), *local, *unpaired, flush=True)
    baselines = []
    for series, runs in zip(("prior", "repeat"), repeats, strict=True):
        for run in runs:
            for group, values in run["groups"].items():
                if values:
                    baselines.append(
                        {
                            "series": series,
                            "name": run["name"],
                            "correction": run["correction"],
                            "group": group,
                            **values,
                            **{k + "_resolution": v for k, v in run["resolution"].items()},
                        }
                    )
    for filename, rows in (
        ("pairs", totals),
        ("regions", regions),
        ("evidence", evidence),
        ("jobs", handoffs),
        ("phases", windows),
        ("tracks", tracks),
        ("baselines", baselines),
    ):
        save(output / (filename + ".csv"), rows)


def _trials(root):
    """Support both resumable batches and the original directories of loose recordings."""
    if (root / "batch.json").is_file():
        for item, path in batch_records(root):
            yield item["name"], path
    else:
        for path in sorted(root.glob("*/metrics.json")):
            yield path.parent.name, path.parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prior", type=Path, required=True)
    parser.add_argument("--repeat", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--faults", type=Path, help="line-faults.yaml 的独立批次目录")
    parser.add_argument("batches", nargs="+", type=Path)
    args = parser.parse_args()
    repeats = []
    for path in (args.prior, args.repeat):
        if path.is_file():
            repeats.append(json.loads(path.read_text()))
        else:
            repeats.append([evaluate(folder) for _, folder in _trials(path)])
    indexed = {}
    for root in args.batches:
        for case, path in _trials(root):
            name, _, side = case.rpartition("-")
            if side not in ("straight", "line"):
                continue
            records = indexed.setdefault(name, {})
            if side in records:
                raise ValueError(f"同组重复 {name}-{side}，请保留单次对照并将复跑单独比较")
            records[side] = trial(path)
    pairs = {k: (v["straight"], v["line"]) for k, v in indexed.items() if len(v) == 2}
    if not pairs or len(pairs) != len(indexed):
        parser.error(f"请给出成对记录，缺失 {sorted(set(indexed) - set(pairs))}")
    report(pairs, repeats, args.output)
    if args.faults:
        rows = [fault_check(path, item) for item, path in batch_records(args.faults)]
        save(args.output / "faults.csv", rows)
        spec = Path(__file__).parents[1] / "experiments/line-faults.yaml"
        expected = sorted(case["name"] for case in yaml.safe_load(spec.read_text())["cases"])
        if sorted(row["case"] for row in rows) != expected or not all(row["verified"] for row in rows):
            parser.error("交接故障证据不完整或与预期不符，请检查 faults.csv")


if __name__ == "__main__":
    main()
