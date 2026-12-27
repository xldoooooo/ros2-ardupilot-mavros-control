"""Per-volume camera estimates, launch budgets and live counters."""

import math
import shutil
from collections import Counter
from heapq import nlargest
from itertools import pairwise
from pathlib import Path

from .cameras.schema import OUTPUTS, select
from .inspection_media.handoff import transient_jpeg
from .recording import ROOT
from .ue.StrawberrySim.Source import storage_guard

# Upper ends rounded up from the two full-site 04 JPEG archive indices, in bytes per pixel.
_JPEG_BPP = {"egl": .19, "ue": .40}
# At 1 m/s, the two routes spent about 3.45 extra seconds per waypoint.
_STOP_S = 3.45
_NAV_S = 19  # The downcam ran 558–559 extra frames at 30 Hz outside the video.
_LOG_BYTES = 64 * 2**20  # Minimum per-record allowance for metadata, logs and indices.
_MANUAL_S = 30 * 60  # Allow a full-site session when a manual route has no end time.


def _single(spec, span, seconds):
    """Use the original image grid and the highest scheduled rate for legacy runs."""
    cfg, lens = spec["experiment"], spec["camera"]
    video = cfg["video"]
    fps = max([video["fps"], *(rate for _, rate in video["fps_changes"])])
    if spec["mode"] == "sample":
        options = cfg["sample"]
        points = spec["scene"]["waypoints"] if options["pose"] is None else []
        seconds = max(1, len(points)) * max(.01, options["hold_s"])
        for a, b in pairwise(points):
            length = math.dist([a[k] for k in "xyz"], [b[k] for k in "xyz"])
            yaw = math.radians(b.get("yaw_deg", 0) - a.get("yaw_deg", 0))
            seconds += max(length / options["speed_m_s"], abs(math.remainder(yaw, math.tau))) + .02
        span = f"样例约 {seconds:g} 秒"
    elif "duration_s" in spec:
        seconds = spec["duration_s"]
        span = f"回放约 {seconds:g} 秒"
    png = spec["mode"] == "sample" and not video["effects"].get("jpeg_quality")
    bpp = 3 if png else _JPEG_BPP.get(video["backend"], _JPEG_BPP["egl"])
    image = lens["width"] * lens["height"] * bpp
    size = {"frames": max(1, math.ceil(fps * seconds)) * image}
    rates = {"frames": fps * image}
    if cfg["inspection"]:
        rates["."] = OUTPUTS["bitrate_bps"] / 8
        size["."] = seconds * rates["."]
    if png:
        span += "，PNG 按未压缩像素量"
    elif video["backend"] == "opencv":
        span += "，JPEG 参照 EGL"
    return span, size, rates


def _payload(spec, manual):
    """Estimate one frozen plan or an explicit continuous subscription window."""
    cfg = spec["experiment"]
    seconds = _MANUAL_S if manual else 60
    span = ("手动时长未定，" if manual else "") + f"按持续订阅 {seconds//60} 分钟"
    if not cfg["camera_rig"]:
        return _single(spec, span, seconds)
    plan = spec["scene"].get("inspection_plan") if cfg["inspection"] and not manual else None
    if plan:
        rounds = len(cfg["inspection_rounds"]) or 1
        seconds = rounds * (plan["route_length_m"] / (cfg["cruise_m_s"] or 1) + _STOP_S * len(plan["waypoints"]))
        photos = rounds * len(plan["checkpoints"])
        span = f"约 {seconds / 60:.1f} 分钟录像"
    else:
        photos = 0
    retention = cfg.get("rig_retention", "full")
    if retention != "full":
        span += f"，{photos} 次抓拍" if plan else "，抓拍原片另计"
    size, rates = Counter({".": 0}), Counter()
    for camera in select(cfg["camera_rig"], cfg["sensors"]).values():
        down = camera["role"] == "navigation"
        outputs = camera["outputs"]
        if not down and not any(outputs[key] for key in ("record", "snapshot", "preview", "ros", "stream")):
            continue
        jpeg = camera["width"] * camera["height"] * _JPEG_BPP[cfg["video"]["backend"]]
        folder = "frames" if down else "rig_frames"
        fps = camera["fps"]
        frames = seconds * fps
        if cfg.get("rig_archive") == "tar" and (outputs["record"] or outputs["snapshot"]):
            # The shared USTAR files are written at the recording root, alongside the movies.
            size[folder] += (photos if down or outputs["snapshot"] else 0) * jpeg
            if down and plan:
                size[folder] += _NAV_S * fps * jpeg
            folder = "."
            jpeg += 1536  # USTAR block, padding and both index entries.
        if cfg["inspection"] and outputs["record"]:
            rate = fps * jpeg if outputs["codec"] == "mjpeg" else outputs["bitrate_bps"] / 8
            rates["."] += rate
            size["."] += seconds * rate
        if transient_jpeg(retention, camera):
            frames = photos if down or outputs["snapshot"] else 0
        else:
            rates[folder] += fps * jpeg
        if down and plan and folder != ".":
            frames += _NAV_S * fps
        size[folder] += frames * jpeg
    return span, size, rates


def _volume(path):
    """Read the actual filesystem without creating the run or its archive directories."""
    while not path.exists() and path != path.parent:
        path = path.parent
    return path.stat().st_dev, shutil.disk_usage(path).free


def _space(size):
    if size < 2**20:
        return f"{size / 1024:.1f} KiB" if size >= 1024 else f"{size:g} B"
    return f"{size / 2**30:.2f} GiB" if size >= 2**30 else f"{size / 2**20:.2f} MiB"


def storage_estimate(spec, output=None, *, manual=False):
    """Keep one small subtotal per case and device without retaining scene or camera data."""
    span, sizes, rates = _payload(spec, manual)
    root = Path(output or spec.get("path") or ROOT / "visual_simulation/local/runs").expanduser()
    volumes, issues = {}, []
    for folder, size in {".": 0, **sizes}.items():
        name = "记录" if folder == "." else folder
        rate = rates.get(folder, 0)
        try:
            device, free = _volume(root / folder)
        except OSError as exc:
            issues.append(f"{name} 累计 {_space(size)}，持续写入 {_space(rate)}/s，可用空间未知 · {exc}")
            continue
        entry = volumes.setdefault(device, {"path": root / folder, "names": [], "size": 0, "rate": 0, "free": free})
        entry["names"].append(name)
        entry["size"] += size
        entry["rate"] += rate
        entry["free"] = min(entry["free"], free)
    return span, volumes, issues


def writes(estimates):
    """Reject unknown destinations and include a log allowance on each recording drive."""
    requests = []
    for _, volumes, issues in estimates:
        if issues:
            raise ValueError("容量预检未通过 · " + " · ".join(issues))
        for entry in volumes.values():
            size = entry["size"]
            if "记录" in entry["names"]:
                size += _LOG_BYTES
            if size * 1.25 > entry["free"]:
                raise ValueError(f"容量预检未通过 · {entry['path']} 可用空间不足")
            requests.append((entry["path"], size))
    return requests


def check_storage(spec, output, *, manual=False):
    """Dry check for interactive previews. The actual launcher reserves again."""
    return storage_guard.claim(writes([storage_estimate(spec, output, manual=manual)]))


def _available(need, free):
    warning = " · 全程留存预计空间不足" if need > free else ""
    return f"可用 {_space(free)}{warning}"


def storage_summary(spec, output=None, *, manual=False):
    """Group all destinations on each device so shared archive mounts count free space once."""
    span, volumes, issues = storage_estimate(spec, output, manual=manual)
    content = "原片与录像" if spec["experiment"]["inspection"] else "原片"
    lines = [f"{content}估算 · {span} · 按仿真时间计算，预检另计日志和 25% 余量", *issues]
    for entry in volumes.values():
        need, free = entry["size"], entry["free"]
        lines.append(f"{'+'.join(entry['names'])} 累计 {_space(need)}，持续写入 {_space(entry['rate'])}/s，"
                     f"{_available(need, free)}")
    if len(volumes) > 1:
        lines.append("独立原片盘按全程留存估算。分卷转存时，暂存峰值取决于转存进度。")
    return "\n".join(lines)


def batch_storage_summary(estimates, jobs):
    """Sum new cases only. Each concurrent case can write several folders on one device."""
    if not estimates:
        return "批次估算 · 无新增原片与录像"
    volumes, unknown = {}, 0
    for _, case, issues in estimates:
        unknown += len(issues)
        for device, entry in case.items():
            volumes.setdefault(device, []).append(entry)
    active = min(jobs, len(estimates))
    lines = [f"批次估算 · 新增 {len(estimates)} 例，最多 {active} 例并行 · 按各例仿真时长和持续写入量估算，日志与分卷另计"]
    for device, entries in volumes.items():
        need = sum(item["size"] for item in entries)
        peak = sum(nlargest(jobs, (item["rate"] for item in entries)))
        free = min(item["free"] for item in entries)
        lines.append(f"设备 {device}（如 {entries[0]['path']}）累计新增 {_space(need)}，"
                     f"并发写入峰值约 {_space(peak)}/s，{_available(need, free)}")
    if unknown:
        lines.append(f"{unknown} 个目录的存储设备未知，未计入分盘汇总，请查看逐例预检。")
    return "\n".join(lines)


def capture_line(row, *, final=False, timeline=None):
    """Keep camera losses in frames distinct from missing audit rows."""
    row = row or {}
    parts = []
    if cameras := row.get("cameras"):
        keys = ("peak", "archive_peak", "missing") if final else ("inflight", "archive", "missing")
        label = "在途峰值/待写峰值/缺失" if final else "在途/待写/累计缺失"
        values = [f"{name} " + "/".join(str(data.get(k, "—")) for k in keys) for name, data in cameras.items()]
        parts.append(f"{label}（帧） " + " · ".join(values))
    if final:
        for name, writer in (("时间线", timeline), ("曝光索引", row.get("exposure_writer"))):
            if not writer:
                continue
            rejected = writer.get("rejected", 0)
            unwritten = writer.get("accepted", 0) - writer.get("written", 0)
            error = writer.get("error")
            if rejected or unwritten or error:
                parts.append(f"{name}拒写 {rejected} 行，已收未写 {unwritten} 行" + (f"（{error}）" if error else ""))
    elif queue := row.get("timeline"):
        warning = "，写入未推进" if queue.get("stalled") else ""
        parts.append(f"时间线待写 {_space(queue['pending_bytes'])}/{_space(queue['capacity_bytes'])}{warning}")
    return " · ".join(parts)


def capture_summary(record):
    """Older records may have terminal statistics but no live samples."""
    settled = record.manifest.get("rig_capture")
    timeline = record.manifest.get("timeline_writer")
    if settled or timeline:
        return capture_line(settled, final=True, timeline=timeline)
    rows = record.streams.get("capture_status")
    return capture_line(rows[-1]) if rows else ""
