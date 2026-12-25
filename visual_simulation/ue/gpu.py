"""Align WDDM engine samples and optional PresentMon events to the UE replay.

On Win64 the viewer and both measurement tools share QueryPerformanceCounter.
Keep source submission, API Present and actual screen updates separate.
"""

import argparse
import csv
import json
from collections import Counter, defaultdict
from itertools import pairwise
from pathlib import Path

import numpy as np

from ..recording import write_json
from .bench import cadence, distribution

MIB = 1024**2  # WDDM memory counters are byte counts.
TICKS_PER_S = 10_000_000  # WDDM Timer100Ns uses a different clock from QPC.


def _read(path):
    with path.open(encoding="utf-8-sig", newline="") as source:
        return list(csv.DictReader(source))


def _samples(rows, frames, qpc, hz):
    """Select the UE-active 3D engine, keeping other parallel queues separate."""
    load = Counter()
    intervals = defaultdict(list)
    for r in rows:
        start, end = int(r["start_qpc"]), int(r["end_qpc"])
        if not qpc[0] <= start < end <= qpc[-1] or int(r["elapsed_100ns"]) <= 0:
            continue
        card = r["adapter"]
        intervals[card, start, end].append(r)
        if r["kind"] == "3D":
            load[card, r["engine"]] += int(r["ue_100ns"])
    if not load or not max(load.values()):
        return None, None, []
    card, engine = max(load, key=load.get)
    points = []
    for (device, start, end), group in sorted(intervals.items()):
        if device != card:
            continue
        gfx = next((r for r in group if r["engine"] == engine), None)
        if not gfx:
            continue
        if points and points[-1]["end_qpc"] > start:
            raise ValueError("GPU 采样区间重叠")
        elapsed = int(gfx["elapsed_100ns"])
        lo, hi = np.searchsorted(qpc, [start, end], side="right")
        point = {
            "start_qpc": start, "end_qpc": end,
            "start_s": (start - qpc[0]) / hz, "end_s": (end - qpc[0]) / hz,
            "submissions": hi - lo,
            "frame_first": frames[lo]["frame"] if hi > lo else None,
            "frame_last": frames[hi - 1]["frame"] if hi > lo else None,
            "ue_3d_pct": 100 * int(gfx["ue_100ns"]) / elapsed,
            "adapter_3d_pct": 100 * int(gfx["total_100ns"]) / elapsed,
            # Legacy pointwise maxima can switch engines and amplify counter spikes.
            "ue_busy_pct": max(100 * int(r["ue_100ns"]) / int(r["elapsed_100ns"]) for r in group),
            "adapter_busy_pct": max(100 * int(r["total_100ns"]) / int(r["elapsed_100ns"]) for r in group),
        }
        for key in ("ue_dedicated", "ue_local", "dedicated", "shared"):
            point[key + "_mib"] = int(gfx[key]) / MIB if gfx[key] else None
        point["elapsed_100ns"] = elapsed
        points.append(point)
    return card, engine, points


def _statistics(points):
    """Preserve low samples and weight mean utilization by measured duration."""
    if not points:
        return {"samples": 0, "covered_s": 0.0}
    durations = np.array([p["end_s"] - p["start_s"] for p in points])
    elapsed = np.array([p.get("elapsed_100ns", dt * TICKS_PER_S) for p, dt in zip(points, durations)])
    result = {"samples": len(points), "covered_s": float(durations.sum()),
              "interval_ms": distribution(1000 * durations)}
    for key in points[0]:
        if not key.endswith(("_pct", "_mib")):
            continue
        values = np.array([p[key] for p in points], dtype=float)
        valid = np.isfinite(values)
        if valid.any():
            data = values[valid]
            weights = elapsed if key.endswith("_pct") else durations
            result[key] = dict(distribution(data), samples=len(data), min=data.min(),
                               p05=np.percentile(data, 5), mean=np.average(data, weights=weights[valid]))
    return result


def _seconds(points, origin, hz):
    """Integrate the raw curves on replay-aligned seconds without padding gaps."""
    metrics = [key for key in points[0] if key.endswith("_pct")]
    bins = []
    for point in points:
        start, end = point["start_qpc"], point["end_qpc"]
        # Split both the numerator and denominator by the fraction of the QPC interval.
        scale = point.get("elapsed_100ns", (end - start) * TICKS_PER_S / hz) / (end - start)
        while start < end:
            index = (start - origin) // hz
            stop = min(end, origin + (index + 1) * hz)
            # A missing sample splits a second into partial segments. Never bridge it.
            if not bins or bins[-1]["second"] != index or bins[-1]["end_qpc"] != start:
                bins.append({"second": index, "start_qpc": start, "start_s": (start - origin) / hz,
                             "elapsed_100ns": 0.0,
                             **dict.fromkeys(metrics, 0.0)})
            part = bins[-1]
            weight = (stop - start) * scale
            part["elapsed_100ns"] += weight
            for key in metrics:
                part[key] += weight * point[key]
            part["end_qpc"] = stop
            start = stop
    for part in bins:
        ticks = part["end_qpc"] - part["start_qpc"]
        part.update(end_s=(part["end_qpc"] - origin) / hz, duration_s=ticks / hz, complete=ticks == hz)
        for key in metrics:
            part[key] /= part["elapsed_100ns"]
    return bins


def _engine_totals(rows, card, points, origin, hz):
    """Compare fixed engines over the same source window. Never add parallel engines."""
    times = {(p["start_qpc"], p["end_qpc"]) for p in points}
    groups = defaultdict(list)
    for row in rows:
        start, end = int(row["start_qpc"]), int(row["end_qpc"])
        elapsed = int(row["elapsed_100ns"])
        if row["adapter"] != card or (start, end) not in times or elapsed <= 0:
            continue
        ue, total = int(row["ue_100ns"]), int(row["total_100ns"])
        groups[row["engine"]].append({
            "start_qpc": start, "end_qpc": end, "elapsed_100ns": elapsed, "kind": row["kind"],
            "ue_100ns": ue, "adapter_100ns": total,
            "ue_pct": 100 * ue / elapsed, "adapter_pct": 100 * total / elapsed,
        })
    totals, timeline = {}, []
    for engine, group in sorted(groups.items()):
        group.sort(key=lambda p: p["start_qpc"])
        bins = _seconds(group, origin, hz)
        kind = group[0]["kind"]
        timeline.extend(dict(engine=engine, kind=kind, **b) for b in bins)
        elapsed = sum(p["elapsed_100ns"] for p in group)
        totals[engine] = s = {
            "kind": kind, "samples": len(group), "elapsed_s": elapsed / TICKS_PER_S,
            "one_second": _statistics([b for b in bins if b["complete"]]),
        }
        for side in ("ue", "adapter"):
            ticks = sum(p[side + "_100ns"] for p in group)
            s[side + "_s"] = ticks / TICKS_PER_S
            s[side + "_pct"] = 100 * ticks / elapsed
            s[side + "_max_pct"] = max(p[side + "_pct"] for p in group)
            s[side + "_over_100"] = sum(p[side + "_pct"] > 100 for p in group)
    sustained = {}
    # A sparse engine may have only a single anomalous reading. Require the same coverage.
    common = [k for k, s in totals.items() if s["samples"] == len(points)]
    for side in ("ue", "adapter"):
        winner = max(common, key=lambda k: totals[k][side + "_pct"])
        sustained[side + "_engine"] = winner
        sustained[side + "_pct"] = totals[winner][side + "_pct"]
    return totals, sustained, timeline


def _write_rows(path, points):
    with path.open("w", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=list(points[0]))
        writer.writeheader()
        writer.writerows(points)


def _present(rows, pid, qpc, hz):
    """Use the main swap chain. Dropped presents never count as visible frames."""
    chains = defaultdict(list)
    for r in rows:
        if int(r["ProcessID"]) != pid:
            continue
        stamp = int(r["QPCTime"])
        if qpc[0] <= stamp <= qpc[-1]:
            chains[r["SwapChainAddress"]].append((stamp, r))
    if not chains:
        return None
    main = max(chains, key=lambda k: len(chains[k]))
    events = sorted(chains[main], key=lambda pair: pair[0])
    submitted, displayed = [], []
    interval_errors = []
    dropped = 0
    for stamp, row in events:
        submitted.append((stamp - qpc[0]) / hz)
        if row["Dropped"] == "1":
            dropped += 1
            continue
        delay = row.get("msUntilDisplayed", row.get("MsUntilDisplayed"))
        if row["Dropped"] != "0" or not delay or delay == "NA":
            continue
        # Reconstruct exact screen ticks. The first recorded interval starts outside our selection.
        screen = stamp + round(float(delay) * hz / 1000)
        if screen <= stamp:
            continue
        gap = row.get("msBetweenDisplayChange")
        if displayed and gap and gap != "NA" and np.isfinite(float(gap)):
            interval_errors.append(abs((screen - displayed[-1]) * 1000 / hz - float(gap)))
        displayed.append(screen)
    updates = sorted(set(displayed))
    return {
        "swap_chain": main, "chain_counts": {k: len(v) for k, v in chains.items()},
        "modes": dict(Counter(r["PresentMode"] for _, r in events)),
        "sync_intervals": dict(Counter(r["SyncInterval"] for _, r in events)),
        "present": cadence(submitted), "dropped": dropped,
        "unconfirmed": len(events) - dropped - len(displayed),
        "duplicate_display_times": len(displayed) - len(updates),
        "display_interval_error_ms": distribution(interval_errors),
        "display": cadence((np.array(updates) - qpc[0]) / hz) if updates else None,
    }


def _desktop(rows, qpc, hz):
    """DWM present-to-display latency is a scheduling indicator, not input latency.

    A static desktop may have long gaps between presents with no blocked work.
    Keep the compositor's latency separate from those gaps and from UE's swap chain.
    """
    events = [r for r in rows if r["Application"].lower() == "dwm.exe" and qpc[0] <= int(r["QPCTime"]) <= qpc[-1]]
    shown = [r for r in events if r["Dropped"] == "0" and r["msUntilDisplayed"] not in ("NA", "")
             and float(r["msUntilDisplayed"]) > 0]
    latency = [float(r["msUntilDisplayed"]) for r in shown]
    screen = sorted({int(r["QPCTime"]) + round(float(r["msUntilDisplayed"]) * hz / 1000) for r in shown})
    render = [float(r["msUntilRenderComplete"]) for r in events if r["msUntilRenderComplete"] not in ("NA", "")
              and float(r["msUntilRenderComplete"]) >= 0]
    drops = sum(r["Dropped"] == "1" for r in events)
    return {
        "presents": len(events), "dropped": drops, "unconfirmed": len(events) - len(shown) - drops,
        "render_complete_ms": distribution(render), "until_displayed_ms": distribution(latency),
        "display_interval_ms": distribution(np.diff(screen) * (1000 / hz)),
    }


def _plot(path, title, points, span):
    """Show real sample widths, shade partial seconds and leave missing spans blank."""
    from matplotlib.figure import Figure

    seconds = "second" in points[0]
    fig = Figure(figsize=(11, 3.4 if seconds else 4.6), layout="constrained")
    axes = fig.subplots(1 if seconds else 2, 1, sharex=True, squeeze=False,
                        gridspec_kw={"height_ratios": (1,) if seconds else (2, 1)})[:, 0]
    load = axes[0]
    # Compare the same physical engine. Video encode or DMA may lead a short sample elsewhere.
    traces = [(load, "adapter_3d_pct", "Adapter · 3D"), (load, "ue_3d_pct", "UE · 3D")]
    if seconds:
        title += "  /  1 s"
        partial = "Partial"
        for part in points:
            if not part["complete"]:
                load.axvspan(part["start_s"], part["end_s"], color="#e4e8ea", label=partial)
                partial = None
    else:
        traces.extend([(axes[1], "dedicated_mib", "Adapter · dedicated"),
                       (axes[1], "ue_dedicated_mib", "UE · dedicated")])
        axes[1].set_ylabel("VRAM (MiB)")
    times = []
    series = {key: [] for _, key, _ in traces}
    for i, p in enumerate(points):
        if i and p["start_qpc"] != points[i - 1]["end_qpc"]:
            times.append(np.nan)
            for values in series.values():
                values.append(np.nan)
        times.extend((p["start_s"], p["end_s"]))
        for key, values in series.items():
            values.extend([p[key]] * 2)
    for ax, key, name in traces:
        ue = key.startswith("ue_")
        ax.plot(times, series[key], color="#006d68" if ue else "#d78322", linewidth=1.6 if ue else 3.2,
                label=name)
    load.set(xlim=(0, span), ylim=(0, max(105, max(series["adapter_3d_pct"]) + 2)), ylabel="Utilization (%)")
    load.set_title(title, loc="left", pad=15, fontsize=13, fontweight="bold")
    axes[-1].set_xlabel("Seconds after warmup")
    axes[-1].set_ylim(bottom=0)
    for ax in axes:
        ax.grid(axis="y", color="#e1e5e6")
        ax.spines[["top", "right"]].set_visible(False)
        ax.legend(loc="lower right", bbox_to_anchor=(1, 1.01), ncol=3, frameon=False)
    fig.savefig(path)


def analyze(folder):
    """Write the aligned timeline, graph and summary alongside the untouched recordings."""
    folder = Path(folder)
    meta = json.loads((folder / "gpu.json").read_text(encoding="utf-8-sig"))
    hz = int(meta["qpc_hz"])
    frames = _read(folder / "frames.csv")
    qpc = np.array([int(r["qpc"]) for r in frames])
    if len(qpc) < 2 or hz <= 0 or np.any(np.diff(qpc) <= 0):
        raise ValueError("需要至少两帧且 QPC 单调递增")
    issues = []
    summary = {"source": cadence((qpc - qpc[0]) / hz), "span_s": (qpc[-1] - qpc[0]) / hz,
               "session": meta["session"], "pid": meta["pid"], "warnings": issues}
    counters = folder / "gpu.csv"
    rows = _read(counters) if counters.exists() else []
    card, engine, points = _samples(rows, frames, qpc, hz)
    if points:
        label = meta["adapters"].get(card)
        if not label:
            issues.append("未能将实测 GPU LUID 映射到设备名")
        summary.update(adapter=card, name=label, engine=engine, **_statistics(points))
        summary["coverage_pct"] = 100 * summary["covered_s"] / summary["span_s"]
        summary["over_100_samples"] = {
            key: sum(p[key] > 100 for p in points) for key in points[0] if key.endswith("_pct")
        }
        engines, sustained, timeline = _engine_totals(rows, card, points, int(qpc[0]), hz)
        summary.update(engines=engines, sustained=sustained)
        if any(summary["over_100_samples"].values()):
            issues.append("单引擎短窗口计数超过 100%，已保留原值。逐窗峰值 busy_pct 易高估，请核对 engines 及 sustained 累计比率")
        if max(sustained["ue_pct"], sustained["adapter_pct"]) > 100:
            issues.append("整段单引擎累计计数仍超过 100%，不能解释为实际占用率")
        options = folder / "options.txt"
        if options.exists() and "-shots=" in options.read_text(encoding="utf-8-sig").lower():
            issues.append("本轮为多机位截图，source 为截图提交节奏，不能当作连续渲染帧率")
        bins = _seconds(points, int(qpc[0]), hz)
        summary["one_second"] = {
            **_statistics([p for p in bins if p["complete"]]),
            "partial": [p for p in bins if not p["complete"]],
            "uncovered_head_s": bins[0]["start_s"],
            "uncovered_tail_s": summary["span_s"] - bins[-1]["end_s"],
            "uncovered_inside_s": sum((b["start_qpc"] - a["end_qpc"]) / hz for a, b in pairwise(bins)),
        }
        _write_rows(folder / "gpu-timeline.csv", points)
        _write_rows(folder / "gpu-seconds.csv", bins)
        _write_rows(folder / "gpu-engine-seconds.csv", timeline)
        try:
            _plot(folder / "gpu.svg", label or card, points, summary["span_s"])
            _plot(folder / "gpu-seconds.svg", label or card, bins, summary["span_s"])
        except ImportError:
            issues.append("缺少 matplotlib，保留 CSV 和 JSON，未绘图")
    else:
        issues.append(meta.get("counter_error", "源帧窗口没有活跃的 UE 3D 计数器完整区间"))
    if "desktop_flags" in meta or "desktop_error" in meta:
        try:
            trace = _read(folder / "desktop.csv")
            summary["desktop"] = _desktop(trace, qpc, hz)
            if meta.get("desktop_rc") != 0 or not summary["desktop"]["until_displayed_ms"]:
                issues.append("桌面合成时序不完整，请核对 desktop-error.log")
        except (OSError, csv.Error, KeyError, TypeError, ValueError, OverflowError) as exc:
            issues.append(meta.get("desktop_error", f"无法解析桌面合成时序 ({exc})"))
    if meta["present_requested"]:
        trace = folder / "present.csv"
        window = None
        if trace.exists():
            try:
                window = _present(_read(trace), meta["pid"], qpc, hz)
            except (csv.Error, KeyError, TypeError, ValueError, OverflowError) as exc:
                issues.append(f"无法解析 present.csv，请核对 --v1_metrics --qpc_time 参数和原始数据 ({exc})")
        summary["window"] = window
        if meta.get("present_rc") != 0 or not window or not window["display"] or window["display"]["frames"] < 2:
            issues.append(meta.get("present_error", "PresentMon 记录缺失或不完整，请检查 present-error.log"))
        if window and (window["unconfirmed"] or window["duplicate_display_times"]):
            issues.append("部分 Present 显示时间缺失或重复，显示间隔只统计确认的不同显示时间")
        if not meta["session"]:
            issues.append("进程位于会话 0，无法验证交互桌面")
    write_json(folder / "gpu-summary.json", summary)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+")
    for folder in parser.parse_args().runs:
        print(folder)
        print(json.dumps(analyze(folder), ensure_ascii=False, allow_nan=False, indent=2))


if __name__ == "__main__":
    main()
