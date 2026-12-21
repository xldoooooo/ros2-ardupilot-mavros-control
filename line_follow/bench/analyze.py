"""Join the two ends of each acquisition by its original timestamp, on one bench host."""
import argparse
import csv
import json
from collections import Counter
from pathlib import Path

from .measure import stats
from .pack import schedule


def visibility(directory, args, before, frames, adopted):
    """Classify the measured source intervals after replay, never in the worker."""
    import yaml

    folder = Path(args["images"]) if args["images"] else directory.parent / "images"
    index = json.loads((folder / "index.json").read_text())
    packets, periods = schedule(index, args["scene"], args["cadence"])
    labels = Path(__file__).parents[1] / "evaluation" / "labels.yaml"
    clips = yaml.safe_load(labels.read_text())["flight"]["clips"]
    visible = [next(v for lo, hi, _, v, _ in clips if lo <= packet[1] < hi) for packet in packets]
    n = len(visible)
    measured = {f["seq"]: f for f in frames}
    accepted = {f["seq"]: int(s["used"]) - f["stamp_ns"] for f, s in adopted}
    duration = [0, 0]
    detections = [0, 0]
    uses = [0, 0]
    reacquired = []
    appearance = None
    mono = before["mono_ns"]
    for seq in range(before["seq"] + 1, frames[-1]["seq"] + 1):
        pos = seq % n
        mono += periods[pos]
        # The sample at the left edge holds until the next acquisition.
        duration[visible[pos - 1]] += periods[pos]
        if visible[pos] and not visible[pos - 1]:
            appearance = mono
        if seq not in measured:
            continue
        f = measured[seq]
        if f["mono_ns"] != mono or f["scene"] != packets[pos][0]:
            raise ValueError(f"Replay timeline mismatch at {seq}")
        detections[visible[pos]] += int("valid" in f)
        if seq in accepted:
            uses[visible[pos]] += 1
            if visible[pos] and appearance is not None:
                reacquired.append((mono + accepted[seq] - appearance) * 1.e-6)
                appearance = None
    return {"visible_s": duration[1] * 1.e-9, "absent_s": duration[0] * 1.e-9,
            "adopted_hz": uses[1] * 1.e9 / duration[1] if duration[1] else None,
            "absent_processed_hz": detections[0] * 1.e9 / duration[0] if duration[0] else None,
            "false_adoptions": uses[0], "reacquisition_ms": stats(reacquired)}


def analyze(directory):
    """Use the measured resource window. Leave unavailable stages and adoption empty."""
    data = json.loads((directory / "summary.json").read_text())
    rows = json.loads((directory / "resources.json").read_text())
    start, stop = rows[0]["wall_ns"], rows[-1]["wall_ns"]
    seconds = (stop - start) * 1.e-9
    data["seconds"] = seconds
    data["wall_mono_delta_us"] = ((stop - start) - (rows[-1]["mono_ns"] - rows[0]["mono_ns"])) / 1000
    if not (directory / "input.json").exists():
        return data
    data["input"] = json.loads((directory / "input.json").read_text())
    frames = [json.loads(line) for line in (directory / "frames.jsonl").read_text().splitlines()]
    before = [f for f in frames if f["stamp_ns"] < start][-1]
    frames = [f for f in frames if start <= f["stamp_ns"] < stop]
    with (directory / "consume.csv").open() as file:
        samples = list(csv.DictReader(file))
    ticks = [s for s in samples if start <= int(s["used"]) < stop]
    arrivals = {int(s["stamp"]): s for s in samples if int(s["stamp"])}
    delivered = [(f, arrivals[f["stamp_ns"]]) for f in frames if f["stamp_ns"] in arrivals]
    adopted = [(f, s) for f, s in delivered if int(s["accepted"])]
    if data["input"]["args"]["scene"] != "camera":
        data["visibility"] = visibility(directory, data["input"]["args"], before, frames, adopted)
    counts = {key: frames[-1][key] - before[key] for key in
              ("selected", "received", "invalid", "missing", "skipped", "expired", "dropped")}
    counts["overwritten"] = counts["received"] - counts["selected"] - counts["skipped"] - counts["expired"]
    counts.update(processed=sum("valid" in f for f in frames),
                  detections=sum(f.get("valid", False) for f in frames),
                  proposals=sum(f["geometry"] for f in frames), consumed=len(delivered),
                  unconsumed=len(frames) - len(delivered) - counts["dropped"], adopted=len(adopted),
                  ipc_skipped=int(ticks[-1]["skipped"]) - int(ticks[0]["skipped"]))
    data["counts"] = counts
    data["hz"] = {key: round(n / seconds, 3) for key, n in counts.items()}
    data["reasons"] = Counter(f["reason"] for f in frames)
    data["sync"] = Counter(f["sync"] for f in frames if "sync" in f)
    data["delta_ms"] = stats([f["delta_ms"] for f in frames if f.get("delta_ms") is not None])
    data["consumer_rejections"] = Counter(s["reason"] for f, s in delivered
                                           if f["geometry"] and not int(s["accepted"]))
    data["timing_ms"] = {name: stats([f[name + "_ms"] for f in frames if name + "_ms" in f])
                         for name in ("capture", "decode", "preprocess", "detect", "geometry", "preview")}
    data["timing_ms"].update(
        ipc=stats([(int(s["received"]) - f["ready_ns"]) * 1.e-6 for f, s in delivered]),
        dispatch=stats([(int(s["used"]) - int(s["received"])) * 1.e-6 for f, s in delivered]),
        consumer=stats([int(s["work_ns"]) * 1.e-6 for s in ticks]),
        first_use=stats([(int(s["used"]) - f["stamp_ns"]) * 1.e-6 for f, s in adopted]),
        image_to_check=stats([(int(s["used"]) - f["stamp_ns"]) * 1.e-6 for f, s in delivered]))
    history = [s for s in ticks if float(s["age_s"]) >= 0]
    data["history"] = {"age_s": stats([float(s["age_s"]) for s in history]),
                           "travel_m": stats([float(s["travel"]) for s in history])}
    data["windows"] = []
    for i in range(round(seconds / 5.)):
        lo, hi = start + i * 5_000_000_000, start + (i + 1) * 5_000_000_000
        used = [(int(s["used"]) - f["stamp_ns"]) * 1.e-6 for f, s in adopted if lo <= f["stamp_ns"] < hi]
        rss = [sum(obj["rss"] for obj in r["processes"].values() if obj["group"] == "load")
               / 2**20 for r in rows if lo <= r["wall_ns"] < hi]
        data["windows"].append({"t": i * 5, "used_hz": len(used) / 5., "latency": stats(used), "rss_mib": stats(rss)})
    slow = [f for f in frames if f.get("slow")]
    if slow:
        first_ok = next((int(s["used"]) for f, s in adopted if f["stamp_ns"] > slow[-1]["stamp_ns"]), None)
        data["after_slow_ms"] = (first_ok - slow[-1]["sent_ns"]) * 1.e-6 if first_ok else None
    return data


def print_summary(name, data):
    """Report idle and applied load separately, percentages are fractions of one core."""
    processes = list(data["processes"].values())
    load = sum(p["cpu"] for p in processes if p["group"] != "control")
    control = sum(p["cpu"] for p in processes if p["group"] == "control")
    hz = data.get("hz", {})
    lag = data.get("timing_ms", {}).get("first_use", {})
    print(f"{name:20} control {control:5.2f} load {load:5.2f} hot {max(p['hottest'] for p in processes):5.2f}"
          f" jitter99 {data['abs_jitter_ms']['p99']:5.3f} >15 {data['over15ms']}"
          f" processed {hz.get('processed', '-')} adopted {hz.get('adopted', '-')} "
          f"age P99 {lag.get('p99', '-')} max {lag.get('max', '-')}")


def tables(results, folder):
    """Export measured runs and individual stages, keeping absent data blank."""
    folder.mkdir(parents=True, exist_ok=True)
    runs, timings, processes = [], [], []
    for name, run in results.items():
        visibility_data = run.get("visibility", {}).copy()
        reacquired = visibility_data.pop("reacquisition_ms", {})
        camera = run.get("camera", {})
        clocks = run["mhz"]
        cpu = run["temp"]["cpu-thermal"]
        runs.append(dict(run=name, version=run["version"], seconds=round(run["seconds"], 3),
                         armed=run["armed"], fcu_connected=run["fcu_connected"], setpoints=run["setpoints"],
                         jitter99_ms=run["abs_jitter_ms"]["p99"], over15ms=run["over15ms"],
                         deadline_misses=run["deadline_misses"],
                         clock_delta_us=run["wall_mono_delta_us"], cpu_c_median=cpu["median"],
                         cpu_c_max=cpu["max"], mhz_median=clocks["median"], mhz_max=clocks["max"],
                         throttle_max=max(run.get("throttle_max", {}).values(), default=None),
                         **{f"cpu{i}_mean": v for i, v in enumerate(run["core_mean"])},
                         **{f"cpu{i}_peak": v for i, v in enumerate(run["core_peak"])},
                         delivered=camera.get("delivered"), seq_lost=camera.get("seq_lost"),
                         input_hz=camera.get("hz", run.get("hz", {}).get("received")),
                         after_slow_ms=run.get("after_slow_ms"),
                         history_max_s=run.get("history", {}).get("age_s", {}).get("max"),
                         travel_max_m=run.get("history", {}).get("travel_m", {}).get("max"),
                         **run.get("counts", {}), **visibility_data))
        for stage, duration in dict(period=run["period_ms"], jitter=run["abs_jitter_ms"],
                                    control=run["work_ms"], uvc=camera.get("period_ms"),
                                    alignment=run.get("delta_ms"), reacquisition=reacquired,
                                    **run.get("timing_ms", {})).items():
            if duration:
                timings.append(dict(run=name, stage=stage, **duration))
        for proc in run["processes"].values():
            processes.append({"run": name, "name": proc["name"], "group": proc["group"], "cpu": proc["cpu"],
                                  "hottest": proc["hottest"], "rss_max_mib": proc["rss_mib"]["max"],
                                  "rss_growth_mib": proc["rss_growth_mib"],
                                  "thread_cpu": " ".join(map(str, proc["threads"].values()))})
    for title, rows in [("runs", runs), ("timing-ms", timings), ("processes", processes)]:
        with (folder / (title + ".csv")).open("w", newline="") as file:
            writer = csv.DictWriter(file, fieldnames=dict.fromkeys(k for row in rows for k in row),
                                    lineterminator="\n")
            writer.writeheader()
            writer.writerows(rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folders", type=Path, nargs="+")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--tables", type=Path)
    options = parser.parse_args()
    results = {}
    for folder in options.folders:
        results[folder.name] = analyze(folder)
        print_summary(folder.name, results[folder.name])
    if options.output:
        options.output.write_text(json.dumps(results, ensure_ascii=False, indent=2))
    if options.tables:
        tables(results, options.tables)
