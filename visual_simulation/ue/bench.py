"""Summarize actual UE rendering and asynchronous image delivery separately."""

import argparse
import csv
import json
from collections import Counter
from pathlib import Path

import numpy as np


def distribution(values):
    """Include the tail even for a run with stalls. Empty samples are not timings."""
    if not len(values):
        return None
    return dict(zip(("median", "p95", "p99", "max"), np.percentile(values, (50, 95, 99, 100))))


def cadence(times):
    """Measure elapsed time between actual completions, not their assigned source PTS."""
    delta = np.diff(times)
    hz = (len(times) - 1) / (times[-1] - times[0]) if len(delta) and times[-1] > times[0] else None
    return {"frames": len(times), "effective_hz": hz, "interval_ms": distribution(1000 * delta)}


def summarize(folder):
    """A delivery queue can finish out of order. Report reordering, holes and duplicates."""
    folder = Path(folder)
    with (folder / "frames.csv").open() as source:
        rows = list(csv.DictReader(source))
    if not rows:
        raise ValueError(f"{folder} 没有源帧")
    wall = np.array([float(row["wall_s"]) for row in rows])
    result = cadence(wall)
    span = float(rows[-1]["t"]) - float(rows[0]["t"])
    result["source_span_s"] = span
    result["elapsed_s"] = wall[-1] - wall[0]
    result["replay_ratio"] = span / result["elapsed_s"] if span > 0 and result["elapsed_s"] else None
    for key in ("apply_ms", "rss_mib", "cpu_pct"):
        if key in rows[0]:
            result[key] = distribution([float(r[key]) for r in rows])
    out = {"render": result}
    delivery = folder / "delivery.csv"
    if not delivery.exists():
        return out
    with delivery.open() as src:
        delivered = list(csv.DictReader(src))
    options = folder / "options.txt"
    flags = options.read_text(encoding="utf-8-sig").splitlines() if options.exists() else []
    names = {r["sensor"] for r in delivered}
    sensors = next((arg.partition("=")[2] for arg in flags if arg.startswith("-Sensors=")), None)
    multi = (folder / "captures.csv").is_file() or any(f.startswith("-CameraRig=") for f in flags)
    expected = {}
    if multi:
        # A disabled, unsubscribed or slower lens is not due on every render row.
        # Use the producer's schedule, including drops in the SITL exposure log.
        if (folder / "exposures.jsonl").is_file():
            with (folder / "exposures.jsonl").open(encoding="utf-8") as log:
                expected = Counter(json.loads(line)["camera_id"] for line in log)
        elif (folder / "delivery.json").is_file():
            summary = json.loads((folder / "delivery.json").read_text(encoding="utf-8"))
            expected = {k: c["expected"] for k, c in summary.get("cameras", {}).items()}
        names.update(expected)
        if sensors and sensors != "all":
            names.update(sensors.split(","))
    elif sensors == "both":
        names.update(("down", "gimbal"))
    elif sensors:
        names.add(sensors)
    # A requested image is one row in live RPC mode. Offline, both lenses can share one row.
    live = any(f.startswith("-StatePort=") for f in flags)
    for name in sorted(names):
        stream = sorted((r for r in delivered if r["sensor"] == name), key=lambda r: float(r["done_s"]))
        starts = [float(r["request_s"]) for r in stream]
        done = np.array([float(r["done_s"]) for r in stream])
        stats = cadence(done)
        stats["latency_ms"] = distribution(1000 * (done - starts))
        stats["reordered"] = int(np.count_nonzero(np.diff(starts) < 0))
        if name in expected:
            stats["expected"] = expected[name]
            stats["missing"] = max(0, expected[name] - len(stream))
            stats["extra"] = max(0, len(stream) - expected[name])
        elif not live and not multi:
            sent = Counter(r["frame"] for r in rows)
            got = Counter(r["frame"] for r in stream)
            stats["missing"] = sum((sent - got).values())
            stats["extra"] = sum((got - sent).values())
        for key in ("readback_ms", "encode_ms", "deliver_ms"):
            stats[key] = distribution([float(r[key]) for r in stream])
        out[name] = stats
    return out


def main():
    """Summarize a set of run directories, preserving each rendering profile."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    results = {folder.name: summarize(folder) for folder in args.runs}
    payload = json.dumps(results, indent=2, allow_nan=False)
    if args.output:
        args.output.write_text(payload + "\n")
    else:
        print(payload)


if __name__ == "__main__":
    main()
