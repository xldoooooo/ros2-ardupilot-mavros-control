"""Compare desktop route passes by QPC. See raster-metrics.md for the protocol."""

import argparse
import csv
import json
import math
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict
from itertools import groupby, pairwise, product
from pathlib import Path

import numpy as np

from .bench import distribution
from .gpu import _present, _read, _samples, _statistics


def _json(path):
    return json.loads(path.read_text(encoding="utf-8-sig")) if path.is_file() else {}


def _csv(path):
    return _read(path) if path.is_file() else []


def _spans(folder, qpc):
    """Use the game thread's inclusive markers. Never crop a pass to fit the ETW data."""
    if qpc:
        yield "manual", qpc, []
        return
    path = folder / "benchmark.csv"
    if path.is_file():
        for (stage, name), group in groupby(_read(path), lambda r: (r["stage"], r["pass"])):
            if stage == "run":
                rows = list(group)
                yield name, (int(rows[0]["qpc"]), int(rows[-1]["qpc"])), rows
        return
    # A7 predates the deterministic route. Preserve the original input bounds.
    starts = {}
    for r in _csv(folder / "drive-events.csv"):
        if r["event"] == "walk_begin":
            starts[r["stage"]] = int(r["qpc"])
        elif r["event"] == "walk_end" and r["stage"] in starts:
            yield r["stage"], (starts.pop(r["stage"]), int(r["qpc"])), []


def rolling(times, start, stop, hz):
    """Count actual updates in [t, t+1s), every 100 ms, including empty windows."""
    count = max(0, (stop - start - hz) * 10 // hz + 1)
    # Round the left boundary upwards to a real QPC tick if hz is not divisible by 10.
    left = start + (np.arange(count, dtype=np.int64) * hz + 9) // 10
    ticks = np.asarray(times, dtype=np.int64)
    fps = np.searchsorted(ticks, left + hz) - np.searchsorted(ticks, left)
    low = [len(list(g)) for below, g in groupby(fps < 55) if below]
    return fps.tolist(), max(low, default=0) / 10


def _intervals(ticks, hz):
    delta = np.diff(np.asarray(ticks, dtype=np.int64))
    ms = delta * 1000 / hz
    return {
        "frames": len(ticks),
        "effective_hz": (len(delta) * hz / (ticks[-1] - ticks[0])
                         if len(delta) and ticks[-1] > ticks[0] else None),
        "mean_budget_delta_ms": ms.mean() - 16.67 if len(ms) else None,
        "interval_ms": distribution(ms),
        "over_budget_pct": 100 * np.count_nonzero(ms > 16.67) / len(ms) if len(ms) else None,
    }


def _timeline(rows, meta, bounds, issues):
    """Keep gpu.py's main-chain accounting and verify the reconstructed timeline."""
    if not rows or not meta.get("pid"):
        issues.append("no_main_chain")
        return {}, {}
    pid, hz = int(meta["pid"]), int(meta["qpc_hz"])
    start, stop = bounds
    stats = _present(rows, pid, bounds, hz)
    if not stats:
        issues.append("no_main_chain")
        return {}, {}
    chain = sorted((r for r in rows if int(r["ProcessID"]) == pid and
                    r["SwapChainAddress"] == stats["swap_chain"]), key=lambda r: int(r["QPCTime"]))
    stamps = [int(r["QPCTime"]) for r in chain]
    if stamps[0] > start or stamps[-1] < stop:
        issues.append("incomplete_etw_span")
    if list(stats["chain_counts"].values()).count(stats["present"]["frames"]) > 1:
        issues.append("ambiguous_main_chain")
    lo, hi = bisect_left(stamps, start), bisect_right(stamps, stop)
    selected = chain[lo:hi]
    shown = {}
    for stamp, row in zip(stamps[lo:hi], selected):
        delay = row.get("msUntilDisplayed", row.get("MsUntilDisplayed"))
        if row["Dropped"] == "0" and delay and delay != "NA":
            ticks = round(float(delay) * hz / 1000)
            if ticks > 0:
                shown.setdefault(stamp + ticks, stamp)
    times = sorted(shown)
    if len(times) != (stats["display"] or {}).get("frames", 0):
        raise ValueError("PresentMon 显示计数与 QPC 时间线不一致")
    # Use integer differences to keep the exact 16.67 / 20 / 33.33 / 50 ms boundaries.
    stats.update(present=_intervals(stamps[lo:hi], hz), display=_intervals(times, hz),
                 head_ms=(stamps[lo] - start) * 1000 / hz, tail_ms=(stop - stamps[hi-1]) * 1000 / hz,
                 present_span_pct=100 * (stamps[hi-1] - stamps[lo]) / (stop - start),
                 tearing=dict(Counter(r.get("AllowsTearing", "") for r in selected)))
    for field in ("msGPUActive", "msInPresentAPI", "msUntilRenderComplete", "msUntilDisplayed"):
        values = [float(r[field]) for r in selected if r.get(field) not in (None, "", "NA")
                  and (field != "msUntilDisplayed" or r["Dropped"] == "0" and float(r[field]) > 0)]
        stats[field] = distribution([v for v in values if math.isfinite(v) and v >= 0])
    if len(times) < 2:
        issues.append("no_display_cadence")
    if stats["unconfirmed"]:
        issues.append("unconfirmed_displays")
    if (stats["display_interval_error_ms"] or {}).get("max", 0) > 1000 / hz + 1e-6:
        issues.append("display_interval_mismatch")
    for a, b in pairwise(selected):
        gap = b.get("msBetweenPresents")
        if gap not in (None, "", "NA") and abs(
                int(b["QPCTime"]) - int(a["QPCTime"]) - float(gap) * hz / 1000) > 1.01:
            issues.append("present_interval_mismatch")
            break
    if set(stats["sync_intervals"]) != {"0"}:
        issues.append("sync_interval")
    return stats, shown


def _stalls(shown, rows, start, hz):
    """Report both the screen interval and the last known pose at its terminating Present."""
    qpc = [int(r["qpc"]) for r in rows]
    for previous, current in pairwise(sorted(shown)):
        ms = (current - previous) * 1000 / hz
        if ms <= 33.33:
            continue
        stamp = shown[current]
        i = bisect_right(qpc, stamp) - 1
        pose = rows[i] if i >= 0 else {}
        yield {
            "previous_display_qpc": previous, "display_qpc": current, "present_qpc": stamp,
            "display_s": (current - start) / hz, "interval_ms": ms,
            "pose_age_ms": (stamp - qpc[i]) * 1000 / hz if i >= 0 else None,
            **{k: pose.get(k, "") for k in (
                "ordinal", "route_s", "source_s", "frame", "phase", "aisle", "body_aisle", "plant_s", "active",
                "eye_x_cm", "eye_y_cm", "eye_z_cm", "pitch_deg", "yaw_deg", "roll_deg")},
            "repeat": False,
        }


def _settings(events, cvars, views, route, issues):
    sizes = Counter(f"{r['width']}x{r['height']}" for r in views)
    settings = {key: sorted({r[key] for r in events}) for key in
                ("scale", "quality", "aa", "vsync", "max_fps", "dynamic_res")}
    settings["view_sizes"] = dict(sizes)
    settings["cvars"] = {k: sorted({r[k] for r in cvars}) for k in cvars[0] if k != "qpc"} if cvars else {}
    for k in ("usage_mib", "budget_mib", "shared_mib"):
        values = [float(r[k]) for r in events if r.get(k) and float(r[k]) >= 0]
        settings[k] = distribution(values)
    if not events or not cvars or not views:
        issues.append("missing_explore_trace")
    if not route:
        issues.append("no_benchmark_route")
        return settings
    r = route[0]
    expected = {"quality": "2", "vsync": "0", "max_fps": "0", "dynamic_res": "0", "scale": r["scale"]}
    for k, v in expected.items():
        if settings[k] != [v]:
            issues.append(k)
    if r["scale"] == "100" and set(sizes) != {f"{r['width']}x{r['height']}"}:
        issues.append("native_size")
    if r["scale"] != "100":
        issues.append("upscaled")
    if any(row["offscreen"] != "0" or float(row["capture_fps"]) != 0 for row in route):
        issues.append("offscreen_or_capture")
    if r["mode"] not in ("raster", "hardware") or any(
            row["rhi_rt"] != ("0" if r["mode"] == "raster" else "1") for row in route):
        issues.append("rhi_mode")
    expected_rt = "0" if r["mode"] == "raster" else "1"
    expected_raster = "1" if r["mode"] == "raster" else "0"
    if any(c["hwrt"] != expected_rt or c["megalights"] != expected_rt or
           c.get("raster") != expected_raster or c.get("rt_active") != expected_rt or
           c.get("no_ray_tracing") != expected_raster for c in cvars):
        issues.append("rt_cvars")
    if any(float(c["plants_per_m"]) != 5 or float(c["vigor"]) != .5 or int(c["light_count"]) != 65
           for c in cvars):
        issues.append("layout")
    # Each aisle has 12 rack circuits at full power and one ceiling circuit at 40%.
    levels = {"full": (1, 1, 1), "default": (.4, 1, round(12.4 / 13, 6))}
    if r["lights"] not in levels or any(
            tuple(float(c[k]) for k in ("light_min", "light_max", "light_level")) != levels[r["lights"]]
            for c in cvars):
        issues.append("light_levels")
    return settings


def _evidence(folder, meta, overrides):
    context = _json(folder / "context.json")
    issues = []
    if not meta.get("session"):
        issues.append("no_desktop_session")
    if meta.get("present_rc") != 0 or not meta.get("present_requested"):
        issues.append("presentmon_incomplete")
    for file in ("process.json", "window.json", "drive-result.json"):
        data = _json(folder / file)
        if any(k in data and data[k] != meta.get(k) for k in ("session", "pid", "qpc_hz")):
            issues.append("mismatch_" + file)
        if data.get("exit_code", 0) or not data.get("completed", True):
            issues.append("incomplete_" + file)
    values = {k: context.get(k) for k in ("global_frame_generation", "global_driver_limit")}
    for key in ("refresh_hz", "driver_frame_generation", "driver_limit"):
        value = context.get(key)
        if overrides.get(key) is not None:
            if value not in (None, "unknown", overrides[key]):
                issues.append("conflict_" + key)
            value = overrides[key]
        values[key] = value
        if key == "refresh_hz":
            if value in (None, "unknown") or not math.isfinite(float(value)) or float(value) <= 60:
                issues.append("refresh_unknown_or_limited")
        elif value != "off":
            issues.append(key)
    return values, issues


def _lifecycle(process, events, start, hz):
    """Keep process-wide exit markers and the last load preceding this pass."""
    marks = {r["event"]: int(r["qpc"]) for r in process}
    used = {}
    for r in events:
        event, stamp = r["event"], int(r["qpc"])
        if event == "frame" or (stamp > start and event not in ("quit", "close")):
            continue
        if event == "start":
            for k in ("index_begin", "index_end", "unload_begin", "unload_end", "import_begin",
                      "import_end", "first_view", "warmup_end", "control_ready"):
                marks.pop(k, None)
            used.clear()
        marks[event] = stamp
        if event in ("import_begin", "import_end", "control_ready") and float(r.get("usage_mib", -1)) >= 0:
            used[event + "_mib"] = float(r["usage_mib"])
    for a, b in (("launch", "app_open"), ("launch", "menu_ready"), ("start", "first_view"),
                 ("start", "control_ready"), ("first_view", "warmup_end"), ("index_begin", "index_end"),
                 ("import_begin", "import_end"), ("unload_begin", "unload_end"),
                 ("quit", "process_exit"), ("close", "process_exit"), ("process_exit", "release")):
        if a in marks and b in marks:
            used[f"{a}_to_{b}_s"] = (marks[b] - marks[a]) / hz
    return used


def _playback(rows, hz, issues):
    """Replay clock, camera movement and zero-order holds are three different observations."""
    base = int(rows[0]["qpc"])
    first = {"fuyang": 287, "jiande": 346}.get(rows[0]["scene"], 0)
    begin, end = float(rows[0]["route_s"]), float(rows[-1]["route_s"])
    lag = [first + float(r["route_s"]) - float(r["source_s"]) for r in rows]
    if min(lag) < -1e-6 or max(lag) > .020:
        issues.append("source_timeline")
    if any(abs((int(r["qpc"]) - base) / hz - float(r["elapsed_s"])) > .00001 or
           abs(float(r["route_s"]) - min(end, begin + float(r["elapsed_s"]))) > .00001 for r in rows):
        issues.append("qpc_timeline")
    if any(int(a["frame"]) > int(b["frame"]) or
           int(a["ordinal"]) + 1 != int(b["ordinal"]) for a, b in pairwise(rows)):
        issues.append("route_discontinuity")
    fields = ("eye_x_cm", "eye_y_cm", "eye_z_cm", "pitch_deg", "yaw_deg", "roll_deg")
    holds = [(a, b) for a, b in pairwise(rows) if a["frame"] == b["frame"]]
    phases = Counter(r["phase"] for r in rows)
    required = {"free": {"left_fruit", "right_leaves", "long_view", "turn_back"},
                "follow": {"cross", "downwash", "return"}}
    if rows[0]["route"] not in required or not required[rows[0]["route"]].issubset(phases):
        issues.append("route_phases")
    return {
        "source_lag_ms": distribution(np.array(lag) * 1000),
        "same_source_pairs": len(holds),
        "moving_camera_on_same_source": sum(any(a[k] != b[k] for k in fields) for a, b in holds),
        "phases": dict(phases),
        "body_aisles": sorted({r["body_aisle"] for r in rows}),
        "active_max": max(int(r["active"]) for r in rows),
        "exposure_ev": sorted({r["exposure_ev"] for r in rows}),
        "hfov_deg": distribution([float(r["hfov_deg"]) for r in rows]),
        "source_frames": [int(rows[0]["frame"]), int(rows[-1]["frame"])],
    }


def _profile(path):
    """Read UE CSV once. FarmTiming.Mark writes FarmOrdinal = benchmark ordinal + 1."""
    samples = {}
    if path.is_file():
        with path.open(encoding="utf-8-sig", newline="") as src:
            rows = csv.reader(src)
            columns = next(rows)
            ordinal = columns.index("FarmOrdinal")
            fields = [(i, k) for i, k in enumerate(columns)
                      if k.startswith(("GPU/", "GPUMem/", "LightCount/", "RHI/", "PSO/")) or k in (
                          "FrameTime", "GameThreadTime", "RenderThreadTime", "RHIThreadTime", "GPUTime",
                          "FarmGameWait", "FarmRenderWait", "CPUUsage_Process")]
            for line in rows:
                # UE repeats its header and appends non-frame metadata.
                if len(line) != len(columns) or line[ordinal] in ("", "0", "FarmOrdinal"):
                    continue
                n = int(line[ordinal]) - 1
                if n in samples:
                    raise ValueError(f"{path} 存在重复 FarmOrdinal {n + 1}")
                samples[n] = {k: float(line[i]) for i, k in fields if line[i]}
    return samples


def _align_profile(samples, route):
    aligned, values = [], defaultdict(list)
    if samples:
        for pose in route:
            frame = samples.get(int(pose["ordinal"]))
            if not frame:
                continue
            aligned.append({**{k: pose[k] for k in ("ordinal", "qpc", "route_s", "source_s", "phase")}, **frame})
            for k, v in frame.items():
                values[k].append(v)
    return aligned, {k: dict(samples=len(v), **distribution(v)) for k, v in values.items()}


def analyze(folder, *, qpc=None, **overrides):
    """Read one process trace and separate every cold and hot pass."""
    folder = Path(folder)
    meta = _json(folder / "gpu.json")
    if not meta and (folder / "benchmark.csv").is_file():
        with (folder / "benchmark.csv").open(encoding="utf-8-sig", newline="") as src:
            meta = dict(qpc_hz=int(next(csv.DictReader(src))["qpc_hz"]), pid=None, session=None)
    if not {"qpc_hz", "pid", "session"}.issubset(meta):
        raise ValueError(f"{folder} 缺少 gpu.json 的进程、会话或时钟信息，无法对齐 PresentMon")
    hz = int(meta["qpc_hz"])
    if hz <= 0:
        raise ValueError("QPC 频率必须为正")
    driver, problems = _evidence(folder, meta, overrides)
    presents = _csv(folder / "present.csv")
    gpu = _csv(folder / "gpu.csv")
    profile = _profile(folder / "passes.csv")
    process = _csv(folder / "process-events.csv")
    focus = [(int(r["qpc"]), r["event"]) for r in process
             if r["event"].startswith("game_")]
    traces = [_csv(folder / f"explore-{k}.csv") for k in ("events", "cvars", "views")]
    result = []
    for name, bounds, route in _spans(folder, qpc):
        start, stop = bounds
        if stop <= start or any(int(a["qpc"]) >= int(b["qpc"]) for a, b in pairwise(route)):
            raise ValueError("轨迹需要至少两帧且 QPC 严格递增")
        issues = problems.copy()
        previous = [v for t, v in focus if t <= start]
        if previous[-1:] != ["game_foreground"] or any(
                start < t <= stop and v != "game_foreground" for t, v in focus):
            issues.append("foreground_interrupted")
        events, cvars, views = ([r for r in rows if start <= int(r["qpc"]) <= stop] for rows in traces)
        settings = _settings(events, cvars, views, route, issues)
        frames = route or [e for e in events if e["event"] == "frame"]
        r = route[0] if route else {}
        keys = ("scene", "route", "lights", "mode", "session", "airframe", "width", "height",
                "scale", "quality", "seed", "cap", "rhi_rt", "offscreen")
        identity = {key: r.get(key, "") for key in keys}
        if route and any(any(row[k] != v for k, v in identity.items()) or int(row["qpc_hz"]) != hz
                         for row in route):
            issues.append("unstable_route_metadata")
        identity["spot"] = r.get("spot", "0")
        identity["route_start_s"] = float(r["route_s"]) if route else None
        identity["route_end_s"] = float(route[-1]["route_s"]) if route else None
        if any(row.get("spot", "0") != "0" for row in route):
            issues.append("spotlight_stress")
        if route and (r["airframe"] != "04" or r["seed"] != {"fuyang": "802", "jiande": "219"}.get(r["scene"])
                      or r["quality"] != "2" or float(r["cap"]) != 0):
            issues.append("preset")
        if stop - start < 60 * hz or (route and (identity["route_start_s"], identity["route_end_s"]) != (0, 64)):
            issues.append("short_or_partial_route")
        if not r:
            identity.update(scene=frames[0]["scene"] if frames else "", route="diagnostic")
        playback = _playback(route, hz, issues) if route else {}
        aligned, metrics = _align_profile(profile, route)
        try:
            window, shown = _timeline(presents, meta, bounds, issues)
        except (KeyError, OverflowError, TypeError, ValueError) as exc:
            window, shown = {}, {}
            issues.append(f"invalid_present_csv ({exc})")
        windows, longest = rolling(sorted(shown), start, stop, hz) if len(shown) > 1 else ([], None)
        stalls = list(_stalls(shown, frames, start, hz))
        failures = []
        if window:
            p = window["present"]["interval_ms"]
            fps = window["display"]["effective_hz"]
            if fps is not None and fps < 60:
                failures.append("display_fps")
            if longest is not None and longest >= 2:
                failures.append("sustained_below_55")
            if p and p["p95"] > 16.67:
                failures.append("present_p95")
            if p and p["p99"] > 20:
                failures.append("present_p99")
            if any(s["interval_ms"] > 50 for s in stalls):
                failures.append("display_over_50")
        samples = frames or [{"qpc": v, "frame": ""} for v in bounds]
        stamps = np.array([int(row["qpc"]) for row in samples])
        card, engine, points = _samples(gpu, samples, stamps, hz)
        counters = _statistics(points)
        counters.update(adapter=meta.get("adapters", {}).get(card), engine=engine,
                        coverage_pct=counters["covered_s"] * 100 * hz / (stop - start))
        result.append({
            **identity, "run": folder.name, "pass": name, "pid": meta["pid"], "desktop_session": meta["session"],
            "start_qpc": start, "end_qpc": stop, "qpc_hz": hz, "seconds": (stop - start) / hz,
            "frames": len(frames), "source_states": len({e["frame"] for e in frames}),
            "source_range": [float(e["source_s"]) for e in (frames[0], frames[-1])] if frames else [],
            "driver": driver, "window": window, "settings": settings, "gpu": counters, "playback": playback,
            "lifecycle": _lifecycle(process, traces[0], start, hz),
            "profile_frames": len(aligned), "profile": metrics, "profile_timeline": aligned,
            "rolling_min_fps": min(windows, default=None), "longest_under_55_s": longest,
            "windows": windows, "stalls": stalls, "over_33_count": len(stalls),
            "over_50_count": sum(s["interval_ms"] > 50 for s in stalls),
            "issues": issues, "failures": failures,
        })
    if not result:
        raise ValueError(f"{folder} 没有完整路线或 walk_begin/end，请提供 --qpc FIRST LAST")
    return result


def _repeat_stalls(group):
    """Flag matching operations within 250 ms across different passes for review."""
    seen = defaultdict(list)
    for segment in group:
        for stall in segment["stalls"]:
            if stall["phase"] and stall["route_s"]:
                seen[segment["mode"], stall["phase"]].append((float(stall["route_s"]), segment, stall))
    for events in seen.values():
        events.sort(key=lambda e: e[0])
        times = [time for time, _, _ in events]
        for t, segment, event in events:
            lo, hi = bisect_left(times, t - .25), bisect_right(times, t + .25)
            event["repeat"] = any(other is not segment for _, other, _ in events[lo:hi])


def _contrast(group, name):
    """For an ordered ABBA quartet compare the two means and retain each spread."""
    result = {}
    rows = [_flat(s) for s in group if s["pass"] == name]
    for metric in ("present_effective_hz", "display_effective_hz", "present_p95_ms", "present_p99_ms",
                   "display_p95_ms", "display_p99_ms", "gpu_active_ms", "usage_mib", "start_to_control_ready_s"):
        a1, b1, b2, a2 = (r.get(metric) for r in rows)
        if None in (a1, b1, b2, a2):
            continue
        before, after = (a1 + a2) / 2, (b1 + b2) / 2
        result[metric] = dict(hardware=before, raster=after, delta=after - before,
                              delta_pct=100 * (after / before - 1) if before else None,
                              hardware_range=abs(a2 - a1), raster_range=abs(b2 - b1))
    return result


def compare(segments):
    """Keep individual gates. Never let an average rescue a failed raster pass."""
    keys = ("scene", "route", "lights", "session", "width", "height", "scale", "quality",
            "cap", "spot", "offscreen", "route_start_s", "route_end_s")
    groups = defaultdict(list)
    for segment in segments:
        groups[tuple(segment[k] for k in keys)].append(segment)
    matrix = []
    for identity, group in groups.items():
        _repeat_stalls(group)
        for s in group:
            s["repeat_count"] = sum(h["repeat"] for h in s["stalls"])
            s["failures"] = [k for k in s["failures"] if k != "repeat_stall"]
            if s["repeat_count"]:
                s["failures"].append("repeat_stall")
            measured = s["window"].get("display", {}).get("effective_hz") and s["windows"]
            s["timing_thresholds_met"] = not s["failures"] if measured else None
            s["status"] = "unverified" if s["issues"] else "failed" if s["failures"] else "pass"
        sequence = [(s["mode"], s["pass"]) for s in group]
        abba = sequence == [(m, p) for m in ("hardware", "raster", "raster", "hardware")
                            for p in ("cold", "hot")]
        pairs = [(a["run"], b["run"]) for a, b in zip(group[::2], group[1::2])]
        abba = abba and all(a == b for a, b in pairs) and len(set(pairs)) == 4
        abba = abba and all(a["end_qpc"] < b["start_qpc"] for a, b in pairwise(group))
        same_source = len({tuple(s["source_range"]) for s in group}) == 1
        hot = [s for s in group if s["mode"] == "raster" and s["pass"] == "hot"]
        cold_stall = any(s["mode"] == "raster" and s["pass"] == "cold" and
                         (s["repeat_count"] or s["over_50_count"]) for s in group)
        status = "pass"
        if not abba or not same_source or any(s["issues"] for s in group):
            status = "unverified"
        elif cold_stall or any(s["failures"] for s in hot):
            status = "failed"
        matrix.append({
            **dict(zip(keys, identity)), "abba": abba, "same_source": same_source, "status": status,
            "raster_hot": len(hot), "raster_hot_pass": sum(s["status"] == "pass" for s in hot),
            "raster_hot_meeting_thresholds": sum(s["timing_thresholds_met"] is True for s in hot),
            "raster_cold_stall": cold_stall,
            **({name: _contrast(group, name) for name in ("cold", "hot")} if abba else {}),
        })
    native = [g for g in matrix if g["width"] == "1920" and g["height"] == "1080" and g["scale"] == "100"
              and g["quality"] == "2" and g["cap"] == g["spot"] == g["offscreen"] == "0"
              and (g["route_start_s"], g["route_end_s"]) == (0, 64)]
    required = set(product(("fuyang", "jiande"), ("free", "follow"), ("default", "full")))
    have = {(g["scene"], g["route"], g["lights"]) for g in native}
    verdict = "unverified"
    if len(native) == 8 and have == required and all(g["status"] != "unverified" for g in native):
        verdict = "pass" if all(g["status"] == "pass" for g in native) else "failed"
    return {"native_1080p": verdict, "missing_groups": [list(x) for x in sorted(required - have)],
            "groups": matrix}


def _flat(s):
    row = {k: v for k, v in s.items() if not isinstance(v, (dict, list))}
    row.update(s["driver"], **s["lifecycle"], issues="|".join(s["issues"]), failures="|".join(s["failures"]))
    row.update({k: s["window"].get(k) for k in
                ("swap_chain", "dropped", "unconfirmed", "duplicate_display_times", "present_span_pct")})
    row["view_sizes"] = "|".join(s["settings"]["view_sizes"])
    row["same_source_pairs"] = s["playback"].get("same_source_pairs")
    row["moving_camera_on_same_source"] = s["playback"].get("moving_camera_on_same_source")
    for metric in ("present", "display"):
        stats = s["window"].get(metric, {})
        row.update({metric + "_" + k: stats.get(k) for k in
                    ("frames", "effective_hz", "over_budget_pct", "mean_budget_delta_ms")})
        for key in ("median", "p95", "p99", "max"):
            row[f"{metric}_{key}_ms"] = (stats.get("interval_ms") or {}).get(key)
    row["gpu_coverage_pct"] = s["gpu"]["coverage_pct"]
    row["ue_3d_pct"] = s["gpu"].get("ue_3d_pct", {}).get("mean")
    row["gpu_active_ms"] = (s["window"].get("msGPUActive") or {}).get("median")
    for k in ("usage_mib", "budget_mib", "shared_mib"):
        row[k] = (s["settings"][k] or {}).get("max")
    return row


def _write(path, rows):
    if rows:
        with path.open("w", encoding="utf-8-sig", newline="") as dest:
            writer = csv.DictWriter(dest, fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
            writer.writeheader()
            writer.writerows(rows)


def report(runs, output=None, **options):
    """Analyze in acquisition order, creating results outside the original traces."""
    if len(set(Path(p).resolve() for p in runs)) != len(runs):
        raise ValueError("同一进程记录不能重复计数")
    if options.get("qpc") and len(runs) != 1:
        raise ValueError("--qpc 只能指定一次进程记录")
    segments = [s for p in runs for s in analyze(p, **options)]
    summary = compare(segments)
    stalls, windows, timeline = [], [], []
    for s in segments:
        label = {k: s[k] for k in ("run", "pass", "scene", "mode", "lights", "route", "spot")}
        timeline.extend({**label, **p} for p in s.pop("profile_timeline"))
        stalls.extend({**label, **h} for h in s.pop("stalls"))
        windows.extend({**label, "start_s": i/10, "display_fps": n} for i, n in enumerate(s.pop("windows")))
    summary["segments"] = segments
    if output:
        output = Path(output)
        payload = json.dumps(summary, allow_nan=False, indent=2, ensure_ascii=False)
        output.mkdir(parents=True)
        _write(output / "segments.csv", [_flat(s) for s in segments])
        _write(output / "stalls.csv", stalls)
        _write(output / "windows.csv", windows)
        _write(output / "profile-timeline.csv", timeline)
        (output / "summary.json").write_text(payload + "\n", encoding="utf-8")
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+", type=Path, help="按采集顺序列出各进程输出目录")
    parser.add_argument("--output", type=Path, required=True, help="新结果目录")
    parser.add_argument("--qpc", type=int, nargs=2, metavar=("FIRST", "LAST"), help="手工诊断区间")
    parser.add_argument("--refresh-hz", type=float, help="已核验的桌面刷新率")
    parser.add_argument("--driver-frame-generation", choices=("off", "on", "unknown"))
    parser.add_argument("--driver-limit", choices=("off", "on", "unknown"))
    result = report(**vars(parser.parse_args()))
    for s in result["segments"]:
        w = s["window"]
        fps = w.get("display", {}).get("effective_hz")
        rate = f"{fps:.3f}" if fps is not None else "N/A"
        print(s["run"], s["pass"], rate, "FPS", s["status"], *s["issues"], *s["failures"])
    print("1080p", result["native_1080p"])


if __name__ == "__main__":
    main()
