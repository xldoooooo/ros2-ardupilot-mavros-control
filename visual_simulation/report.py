"""Offline verification report from existing batches, with no ROS or Qt dependency.

The report reads evidence only. Rendered traces are reduced for display, while
all pass/fail decisions and distributions refer to original observations.
"""

import argparse
import json
import math
import os
from collections import defaultdict
from itertools import groupby, pairwise
from pathlib import Path
from urllib.parse import quote

from .inspection_media.volume_io import volume_location
from .line.collect import reacquisitions
from .metrics import _control, _errors, odin_delivery, stats
from .recording import batch_records


def _read(path, default=None):
    return json.loads(path.read_text(encoding="utf-8")) if path.is_file() else default


def _lines(path):
    if path.is_file():
        with path.open("rb") as src:
            for line in src:
                yield json.loads(line)


def _link(file, base):
    """Link local evidence, including spaces and non-ASCII filenames."""
    return quote(os.path.relpath(file.resolve(), base.resolve()), safe="/")


def _profile(path):
    for row in _lines(path):
        row.pop("processes", None)
        yield row


def _usage(profile, manifest):
    """Use only samples from this record. One CPU core contributes 100 percent."""
    lo, hi = manifest.get("started_ns"), manifest.get("finished_ns")
    if not (lo and hi):
        return {}
    samples = [r for r in profile if lo <= r["unix_ns"] <= hi]
    fields = ("cpu_pct", "rss_mib", "gpu_pct", "gpu_mib", "write_mib_s", "host_cpu_pct")
    summary = {key: stats(r.get(key) for r in samples) for key in fields}
    edges = [lo, *(r["unix_ns"] for r in samples), hi]
    if samples:
        summary["longest_gap_s"] = max(b - a for a, b in pairwise(edges)) / 1e9
    return summary


def _cadence(stamps):
    """Measure host-side delivery separately from the camera's exposure clock."""
    if len(stamps) < 2 or any(t is None for t in stamps):
        return None
    span = stamps[-1] - stamps[0]
    return {
        "hz": (len(stamps) - 1) * 1e9 / span if span > 0 else None,
        "interval_ms": stats((b - a) / 1e6 for a, b in pairwise(stamps)),
    }


def _rounds(path, base, manifest):
    rows = manifest.get("inspections") or (
        [manifest["inspection"]] if manifest.get("inspection") else []
    )
    for i, row in enumerate(rows, 1):
        folder = path / "media"
        if manifest.get("inspections"):
            folder /= f"round-{i:02d}"
        frames = list(_lines(folder / "gimbal.jsonl"))
        seconds = (
            frames[-1]["source_s"] - frames[0]["source_s"] if len(frames) > 1 else 0
        )
        timings = {
            key: stats(r.get(key) for r in frames)
            for key in (
                "render_ms",
                "jpeg_ms",
                "gpu_draw_ms",
                "gpu_read_ms",
                "physics_ms",
                "shadow_ms",
                "total_ms",
                "event_queue",
                "packet_queue",
            )
        }
        timings["exposure_to_encoder_ms"] = stats(
            (r["encoded_ns"] - r["sample_ns"]) * 1e-6 for r in frames
        )
        pipe = list(_lines(folder / "pipe.jsonl"))
        timings.update(
            {k: stats(r.get(k) for r in pipe) for k in ("queue_ms", "write_ms")}
        )
        samples = {r["frame"]: r["sample_ns"] for r in frames}
        timings["exposure_to_mux_ms"] = stats(
            (r["muxed_ns"] - samples[r["frame"]]) * 1e-6 for r in pipe
        )
        timings["mux_cadence"] = _cadence([r["muxed_ns"] for r in pipe])
        videos = []
        for entry in _read(folder / "inventory.json", []):
            if entry["kind"] == "video":
                public = (folder / "public").resolve()
                video = (public / entry["ftp_path"].lstrip("/")).resolve()
                if video.is_relative_to(public) and video.is_file():
                    videos.append(_link(video, base))
        yield {
            "terminal": row.get("terminal"),
            "scenario": row.get("scenario"),
            "sender_video": (
                _link(folder / "processing.mp4", base)
                if row.get("scenario") == "failed_video"
                and (folder / "processing.mp4").is_file()
                else None
            ),
            "ticket": row.get("ticket"),
            "photos": row.get("photos"),
            "frames": len(frames),
            "dropped": row.get("dropped"),
            "hz": (len(frames) - 1) / seconds if seconds else None,
            "error": row.get("error"),
            "timings": timings,
            "videos": videos,
            "delivery": row.get("timings"),
            "path": _link(folder, base),
            "command": row.get("command_id"),
            "points": row.get("point_nos"),
        }


def _sparse(rows, limit=480):
    """Keep both endpoints and a bounded number of drawing samples."""
    if len(rows) <= limit:
        return rows
    return [rows[round(i * (len(rows) - 1) / (limit - 1))] for i in range(limit)]


def _landing(states, events, manifest):
    """Separate observed LAND on failure from explicit driver cleanup."""
    failed = next((e["t"] for e in events if e.get("stage") == "failed"), None)
    commanded = next((e["t"] for e in events if e.get("command") == "land"), None)
    mode = next(
        (s["t"] for s in states if s.get("autopilot") == "LAND" and s.get("armed")),
        None,
    )
    grounded = [s["t"] for s in states if s.get("on_ground") and not s.get("armed")]
    if not any(s.get("armed") for s in states):
        label = "无解锁记录"
    elif not grounded or not states[-1].get("on_ground") or states[-1].get("armed"):
        label = "未确认落地"
    elif commanded is not None:
        label = "显式降落" if failed is None else "有降落命令"
    elif failed is not None and mode is not None and grounded[-1] > mode:
        label = "自主 LAND"
    else:
        label = "已落地"
    if manifest.get("inspections"):
        label = (
            "多轮已落地"
            if all(i.get("landed") for i in manifest["inspections"])
            else "分轮复核"
        )
    return {
        "label": label,
        "failed_s": failed,
        "land_command_s": commanded,
        "land_mode_s": mode,
    }


def _crossing(path, world, streams):
    """Reconstruct timing offline. No future motion or contact data reaches the planner."""
    import numpy as np

    from .geometry import boxes_at
    from .scanner import _signed, planned_clearance

    plans = streams["plans"]
    moving = [b for b in world.get("boxes", []) if b.get("velocity_m_s")]
    if not moving or not plans or not streams["truth"]:
        return None
    truth = streams["truth"]
    poses = {r["t"]: r["pose"] for r in truth}
    times = np.array(list(poses))
    positions = np.array(list(poses.values()))[:, :3]
    transitions = []
    last = None
    for plan in plans:
        state = (plan["request"], plan["status"], plan["detail"])
        if not plan.get("sequence") or state == last:
            continue
        last = state
        transitions.append(
            {k: plan[k] for k in ("t", "sequence", "request", "status", "detail")}
        )
    waits = []
    for row in streams["events"]:
        if row.get("stage") != "command" or "避障制动等待" not in row.get("detail", ""):
            continue
        pose = min(truth, key=lambda r: abs(r["t"] - row["t"]))
        velocity = pose.get("velocity")
        waits.append(
            {
                "t": row["t"],
                "detail": row["detail"],
                "speed": math.hypot(*velocity[:2]) if velocity else None,
            }
        )
    objects = []
    for box in moving:
        start, end = box.get("active_s", (0, math.inf))
        half = np.array(box["size"]) / 2
        active = (times >= start) & (times < end)
        t = times[active]
        delta = (
            positions[active]
            - box["center"]
            - (t[:, None] - start) * box["velocity_m_s"]
        )
        gap = _signed(delta, half)
        inside = t[gap <= 0]
        matches = []
        # Only count face coincidences on noiseless, exactly registered scans.
        # A synthetic return does not imply that the planner accepted the point.
        if not world["lidar"]["noise_m"]:
            for scan in streams["scans"]:
                stamp = scan["t"]
                if not start <= stamp < end or stamp not in poses:
                    continue
                if not np.allclose(poses[stamp], scan["estimate"], atol=1e-8, rtol=0):
                    continue
                center = boxes_at([box], stamp)[0]["center"]
                file = (path / scan["path"]).resolve()
                if not file.is_relative_to((path / "scans").resolve()):
                    raise ValueError("点云文件位于记录外")
                points = np.load(file, allow_pickle=False)
                count = np.count_nonzero(np.abs(_signed(points - center, half)) < 1e-5)
                matches.append([stamp, int(count)])
        hits = [stamp for stamp, count in matches if count]
        objects.append(
            {
                "box": box["id"],
                "scans": len(matches),
                "hits": len(hits),
                "first": hits[0] if hits else None,
                "last": hits[-1] if hits else None,
                "inside": len(inside),
                "entry": float(inside[0]) if len(inside) else None,
                "exit": float(inside[-1]) if len(inside) else None,
                "samples": _sparse(
                    [[round(s, 4), round(g * 1000, 2)] for s, g in zip(t, gap)]
                ),
            }
        )
    return {
        "extrapolated": planned_clearance(plans, world["boxes"], extrapolate=True),
        "transitions": transitions,
        "waits": waits,
        "objects": objects,
    }


def _prechecks(rows, frames):
    """Pair actual service replies with the same exposure, keeping separate search legs."""
    for (_, tag_id, phase), group in groupby(
        rows, key=lambda r: (r.get("token"), r.get("tag_id"), r.get("phase"))
    ):
        replies = list(group)
        matched = full = linked = 0
        examples = []
        for row in replies:
            frame = frames.get((row.get("frame"), row.get("stamp_ns")))
            if frame is None:
                continue
            linked += 1
            target = [v for v in frame["tags"] if v["id"] == tag_id]
            if len(target) != 1 or "in_frame" not in target[0]:
                continue
            matched += 1
            inside = target[0]["in_frame"]
            full += int(inside)
            corners = 4 if inside else len(target[0].get("visible_corners", []))
            examples.append((corners, row, frame))
        result = {
            "phase": phase,
            "tag": tag_id,
            "start_s": replies[0]["t"],
            "replies": len(replies),
            "linked": linked,
            "matched": matched,
            "full": full,
            "detected": sum(bool(r["visible"]) for r in replies),
        }
        if examples:
            corners, row, frame = max(examples, key=lambda e: e[0])
            image = Path(frame["path"])
            if image.parent == Path("frames") and image.name not in (".", ".."):
                result.update(
                    corners=corners,
                    frame=row["frame"],
                    source_s=frame["t"],
                    path=quote(frame.get("volume") or str(image)),
                    visible=row["visible"],
                )
                if frame.get("volume"):
                    result["member"] = image.as_posix()
        yield result


def _trace(path, manifest, jobs, gap):
    """Recompute independent timing and handover evidence, even for older runs."""
    streams = defaultdict(list)
    active = []
    deliveries = []
    render_cost = defaultdict(list)
    frames = {}
    keys = (
        "truth",
        "reference",
        "extnav",
        "control",
        "status",
        "events",
        "raw",
        "frames",
        "plans",
        "scans",
        "precheck",
    )
    prefixes = tuple(f'{{"stream":"{k}",'.encode() for k in keys)
    with (path / "timeline.jsonl").open("rb") as source:
        for line in source:
            if not line.startswith(prefixes):
                continue
            row = json.loads(line)
            name = row["stream"]
            if name == "frames":
                deliveries.append(row.get("arrival_ns"))
                for field in ("physics_ms", "shadow_ms"):
                    if field in row:
                        render_cost[field].append(row[field])
                if manifest["experiment"].get("tag_search"):
                    location = volume_location(row)
                    frames[(row["frame"], row["stamp_ns"])] = {
                        "t": row["t"],
                        "path": row["path"],
                        "volume": location[0] if location else None,
                        "tags": row.get("annotations", {}).get("tags", []),
                    }
                if row.get("subscribed") or row.get("shared"):
                    active.append(row["latency_s"] * 1000)
                continue
            if name in ("truth", "extnav"):
                row = {
                    k: row[k] for k in ("t", "pose", "valid", "velocity") if k in row
                }
            if name == "raw":
                keys = ("t", "pose", "valid", "stamp_ns", "arrival_ns", "published_ns")
                row = {k: row[k] for k in keys if k in row}
            streams[name].append(row)
    for rows in streams.values():
        rows.sort(key=lambda x: x["t"])
    truth, control = streams["truth"], streams["control"]
    timing = _control(streams)
    surface = None
    world = manifest["scene"].get("world", {})
    if gap and gap["collision"]:
        from .scanner import clearance, contact_bounds

        # Recompute auxiliary geometry on old timelines. Keep original metrics
        # and verdict intact and expose disagreement, if any.
        check = clearance(truth, world["boxes"], world.get("body"))
        surface = {
            "by_kind_m": check["by_kind_m"],
            "gap_m": check["clearance_m"],
            "tips": [row for row in check["contacts"] if row.get("tip_witness")],
        }
        if world.get("model") == "factory":
            surface["mesh"] = contact_bounds(
                truth, world, gap, manifest.get("assets", {})
            )
    states = streams["status"]
    phases = [e["phase"] for e in streams["events"] if e["stage"] == "search"]
    resets = [e for e in streams["events"] if e["stage"] == "inspection_reset"]
    trace = {
        "position": [[round(r["t"], 4), *r["pose"][:3]] for r in _sparse(truth, 800)]
    }
    for src in ("raw", "extnav", "reference"):
        offset = manifest["experiment"]["offset"] if src == "raw" else [0, 0]
        errors = _errors(truth, _sparse(streams[src]), offset)
        trace[src] = [
            [round(t, 4), round(e * 1000, 2) if e is not None else None]
            for t, _, _, e in errors
        ]
    # No interpolation across missing diagnostics. Keep the actual adjacent
    # timestamps so an observer hole is distinguishable from a control period.
    handovers = []
    reference = {r.get("stamp_ns"): r for r in streams["reference"]}
    for job in jobs:
        stamp = job["times"].get("active")
        pair = next(
            (
                (a, b)
                for a, b in pairwise(control)
                if stamp and a["t"] < stamp <= b["t"]
            ),
            None,
        )
        change = {}
        if pair:
            a, b = pair
            x, y = (reference.get(row.get("stamp_ns")) for row in pair)
            if x and y and y["seq"] == x["seq"] + 1:
                change = {
                    "interval_ms": (b["t"] - a["t"]) * 1000,
                    "reference_mm": math.dist(x["pose"][:3], y["pose"][:3]) * 1000,
                    "dob_delta": math.dist(a["dob"], b["dob"]),
                }
        handovers.append(
            {
                "tag": job.get("tag_id"),
                "active": stamp,
                "accepted": job.get("accepted"),
                "fused": job["times"].get("fused"),
                "outcome": job.get("outcome"),
                "window": job.get("window"),
                "physical": (job.get("hover") or {}).get("physical"),
                **change,
            }
        )
    return {
        "curves": trace,
        "tracking": timing,
        "render_cost": {field: stats(values) for field, values in render_cost.items()},
        "odin_delivery": odin_delivery(streams["raw"]),
        "geometry": surface,
        "crossing": _crossing(path, world, streams),
        "handovers": handovers,
        "search": phases,
        "prechecks": list(_prechecks(streams["precheck"], frames)),
        "reacquired": list(reacquisitions(streams["events"])),
        "resets": resets,
        "active_latency_ms": stats(active),
        "delivery": _cadence(deliveries),
        "flight_modes": sorted({s["autopilot"] for s in states if s.get("autopilot")}),
        "landing": _landing(states, streams["events"], manifest),
    }


def _case(root, row, folder, profile, base):
    """Preserve business outcomes even when an independent quality gate fails."""
    case = {
        "group": root.name,
        "name": row["name"],
        "status": row.get("status"),
        "seed": row.get("seed"),
        "path": _link(folder, base),
        "error": row.get("error"),
        "unmet": row.get("unmet"),
        "missing": row.get("missing", []),
        "verdict": "incomplete",
        "evidence": row.get("evidence"),
    }
    try:
        m = _read(folder / "manifest.json")
        metrics = _read(folder / "metrics.json")
        if not m or not metrics:
            raise ValueError("缺少清单或指标")
        cfg, scene = m["experiment"], m["scene"]
        case.update(
            mode=m["mode"],
            scene=scene["name"],
            code=m.get("code"),
            reproduce=m.get("reproduce"),
            opts=cfg,
        )
        if not m.get("finished_ns"):
            raise ValueError(f"进程返回 {row.get('code')}，缺少正常结束记录")
        case.update(
            camera=m["camera"]["name"] if m["camera"] is not None else "无图",
            seed=m["seed"],
            renderer=m.get("egl_device"),
            flight_status=m.get("flight_status"),
            stack=m.get("stack"),
            line=m.get("line_counts"),
            resources=_usage(profile, m),
            media=list(_rounds(folder, base, m)),
            down=metrics["camera"],
            waypoints=metrics.get("waypoints", []),
            landed=metrics.get("landed"),
            errors=metrics["errors"],
            sync=metrics.get("synchronization"),
            timing=metrics.get("timing"),
            resolution=metrics.get("resolution"),
            clearance=metrics.get("clearance"),
            planned=metrics.get("planned_clearance"),
            duration=(m["finished_ns"] - m["started_ns"]) / 1e9,
        )
        case.update(
            _trace(folder, m, metrics.get("jobs", []), metrics.get("clearance"))
        )
        if row["status"] != m["status"] or m["status"] != metrics["status"]:
            raise ValueError("批次、清单和指标状态不一致")
        if row.get("evidence_complete", True):
            old = (
                (
                    "completed"
                    if row.get("expected") == "complete"
                    else "expected_failure"
                )
                if row.get("passed")
                else "unmet"
            )
            case["verdict"] = row.get("outcome", old)
        elif any("目标中心未入镜" in s for s in case["missing"]):
            # A verified visual failure is distinct from missing files.
            case["verdict"] = "unmet"
    except (
        ValueError,
        OSError,
        KeyError,
        IndexError,
        TypeError,
        AttributeError,
    ) as exc:
        case["missing"] = [*case["missing"], str(exc)]
    return case


def _benchmarks(folders, base):
    for folder in folders:
        path = folder / "benchmark.json"
        if not path.exists():
            path = folder / "bench.json"
        if path.is_file():
            result = _read(path)
            yield {"name": folder.name, "path": _link(path, base), "result": result}


def generate(batches, output, *, bench=(), gallery=(), extra=()):
    """Write one offline HTML file. Video and full-size files stay relative to it."""
    base = output.resolve().parent
    data = {
        "cases": [],
        "gallery": [],
        "bench": list(_benchmarks(bench, base)),
        "extra": {},
    }
    for path in extra:
        data["extra"][path.stem] = {"path": _link(path, base), "data": _read(path)}
    for name, path in gallery:
        if not path.is_file() or path.suffix.lower() not in (".png", ".jpg", ".jpeg"):
            raise ValueError(f"截图路径无效 {path}")
        data["gallery"].append([name, _link(path, base)])
    for root in batches:
        samples = list(_profile(root.with_name(root.name + "-profile.jsonl")))
        for row, folder in batch_records(root):
            print(f"{root.name} / {row['name']}", flush=True)
            data["cases"].append(_case(root, row, folder, samples, base))
    template = Path(__file__).with_name("report.html").read_text(encoding="utf-8")
    payload = json.dumps(
        data, ensure_ascii=False, allow_nan=False, separators=(",", ":")
    ).replace("<", "\\u003c")
    base.mkdir(parents=True, exist_ok=True)
    output.write_text(template.replace("__DATA__", payload), encoding="utf-8")
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("batch", type=Path, nargs="+")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--bench", type=Path, nargs="+", default=[])
    parser.add_argument(
        "--gallery", action="append", nargs=2, default=[], metavar=("TITLE", "PATH")
    )
    parser.add_argument("--extra", type=Path, nargs="+", default=[])
    args = parser.parse_args()
    if args.output.suffix != ".html" or args.output.resolve() == Path(
        __file__
    ).with_name("report.html"):
        parser.error("请指定新的 HTML 结果文件")
    generate(
        args.batch,
        args.output,
        bench=args.bench,
        gallery=[(title, Path(path)) for title, path in args.gallery],
        extra=args.extra,
    )


if __name__ == "__main__":
    main()
