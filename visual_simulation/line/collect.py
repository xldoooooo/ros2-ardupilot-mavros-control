"""Link private observations and actual control decisions to the public recording.

Run only after controller shutdown. No geometric inference from a scene enters
the observer or the controller. Source times and decision times stay separate.
"""

import gzip
import json
from pathlib import Path

LABELS = {
    "start": "巡线航点任务开始",
    "stop": "巡线任务结束",
    "release_requested": "交出巡线相机",
    "released": "巡线进程已回收",
    "calibration_hold": "已入点，正式采样和融合期间暂停巡线修正",
    "applied": "校准已应用，暂停巡线",
    "fused": "校准融合稳定",
    "settling": "悬停参考仍随融合移动，保持物理锚点",
    "resume": "资源已释放，巡线恢复",
    "gap": "失去可用图像观测",
    "extension": "沿可信几何延长",
    "straight": "原直线参考",
    "returning": "旧几何已停用，平滑回到原航线",
    "reacquired": "重获并采用",
    "first": "首次采用",
    "open": "巡线相机订阅",
    "close": "巡线相机释放",
    "injected_exit": "模拟巡线进程退出",
}


def decisions(directory):
    """Only values logged by the production controller count as adopted corrections."""
    for path in sorted(Path(directory).glob("onboard-control-diagnostics-*.log")):
        with path.open() as log:
            for line in log:
                if line.startswith("[LINE_FOLLOW] ") and line.endswith("\n"):
                    yield json.loads(line.split(" ", 1)[1])


def reacquisitions(events):
    """Require actual adoption before and after a visual gap on the same leg."""
    previous = missing = None
    for row in events:
        key = tuple(row.get(k) for k in ("session", "task", "segment", "revision"))
        stage = row["stage"]
        if stage in ("line_first", "line_reacquired") and "frame" in row:
            if (stage == "line_reacquired" and missing and previous == key
                    and row["frame"] > missing["frame"] and row["source_t"] > missing["source_t"]):
                yield {"lost_s": missing["t"], "adopted_s": row["t"],
                       "lost_frame": missing["frame"], "adopted_frame": row["frame"]}
            previous, missing = key, None
        elif (stage == "line_extension" and previous == key
              and "未见黑线" in row["detail"] and "frame" in row):
            missing = row
        elif stage in ("line_start", "line_stop", "line_calibration_hold", "line_applied", "line_fused"):
            previous = missing = None


def trace_file(path):
    """Find a plain worker trace or its lossless multi-camera archive."""
    for candidate in (path, path.with_name(path.name + ".gz")):
        if candidate.is_file():
            return candidate
    return None


def trace(path):
    """Discard an incomplete final write before decoding its possibly partial UTF-8."""
    source = trace_file(path)
    if source is None:
        return
    reader = gzip.open if source.suffix == ".gz" else open
    with reader(source, "rb") as log:
        for line in log:
            if line.endswith(b"\n"):
                yield json.loads(line)


def append_line(rec, frames):
    """Append measured target, correction and transition events on the recording clock."""
    logs = rec.path / "logs"
    count = adopted = unmatched = 0
    with (rec.path / "line.jsonl").open("x") as output:
        for row in trace(logs / "line-input.jsonl"):
            if "event" in row:
                name = row["event"]
                rec.event("line_" + name, LABELS[name], t=rec.seconds(row["ns"]))
                continue
            if "state" in row:
                continue
            stamp = row["stamp_ns"]
            if stamp not in frames:
                unmatched += 1
                continue
            number, t = frames[stamp]
            metrics = row.get("metrics", {})
            reply = row.get("reply", {})
            geometry = reply.get("geometry")
            result = {
                "frame": number,
                "stamp_ns": stamp,
                "output_ns": row["ready_ns"],
                "source_clock": "system",
                "kind": "line",
                "estimate": {
                    "segments": metrics.get("segments", []),
                    "geometry": geometry,
                    "width_px": metrics.get("width_px"),
                },
                "quality": metrics.get("quality", 0.0),
                "valid": geometry is not None and row["sent"],
                "reason": row.get("reason", reply.get("reason", "")),
            }
            output.write(json.dumps(result, ensure_ascii=False, allow_nan=False) + "\n")
            rec.append("line_image", t, frame=number, **row)
            count += 1

    state = None
    seen = False
    for row in decisions(logs):
        t = rec.seconds(row["time_ns"])
        rec.append("line", t, **row)
        name = row["event"]
        context = {k: row[k] for k in ("task", "segment", "revision", "session", "camera")}
        if row["frame_ns"] in frames:
            context["frame"], context["source_t"] = frames[row["frame_ns"]]
        if name == "observed":
            adopted += 1
            if state != name:
                event = "reacquired" if seen else "first"
                rec.event("line_" + event, LABELS[event], t=t, **context)
            seen = True
        elif name in ("extension", "straight", "returning"):
            if state == "observed":
                rec.event("line_gap", LABELS["gap"], t=t, **context)
            if state != name:
                rec.event("line_" + name, LABELS[name] + " · " + row["reason"], t=t, **context)
        else:
            rec.event("line_" + name, LABELS.get(name, name), t=t, **context)
        state = name
    rec.update(line_counts={"images": count, "adopted": adopted, "unmatched": unmatched})
