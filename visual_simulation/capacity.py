"""Advisory storage estimates and live counters for the existing camera pipelines."""

import math
import shutil
from collections import Counter
from pathlib import Path

from .cameras.schema import OUTPUTS, select
from .inspection_media.handoff import transient_jpeg
from .recording import ROOT

# Upper ends rounded up from the two full-site 04 JPEG archive indices, in bytes per pixel.
_JPEG_BPP = {"egl": .19, "ue": .40}
# At 1 m/s, the two routes spent about 3.45 extra seconds per waypoint.
_STOP_S = 3.45
_NAV_S = 19  # The downcam ran 558–559 extra frames at 30 Hz outside the video.


def _single(spec, span):
    """Use the original image grid and the highest scheduled rate for legacy runs."""
    cfg, lens = spec["experiment"], spec["camera"]
    video = cfg["video"]
    fps = max([video["fps"], *(rate for _, rate in video["fps_changes"])])
    seconds = 60
    if spec["mode"] == "sample" and (cfg["sample"]["pose"] is not None or not spec["scene"]["waypoints"]):
        seconds = cfg["sample"]["hold_s"]
        span = f"定姿 {seconds:g} 秒"
    png = spec["mode"] == "sample" and not video["effects"].get("jpeg_quality")
    bpp = 3 if png else _JPEG_BPP.get(video["backend"], _JPEG_BPP["egl"])
    size = {"frames": max(1, math.ceil(fps * seconds)) * lens["width"] * lens["height"] * bpp}
    if cfg["inspection"]:
        size["."] = seconds * OUTPUTS["bitrate_bps"] / 8
    if png:
        span += "，PNG 按未压缩像素量"
    elif video["backend"] == "opencv":
        span += "，JPEG 参照 EGL"
    return span, size


def _payload(spec, manual):
    """Estimate one frozen plan or one minute of continuous subscription."""
    cfg = spec["experiment"]
    span = "手动时长未定，按持续订阅 1 分钟" if manual else "按持续订阅 1 分钟"
    if not cfg["camera_rig"]:
        return _single(spec, span)
    plan = spec["scene"].get("inspection_plan") if cfg["inspection"] and not manual else None
    if plan:
        rounds = len(cfg["inspection_rounds"]) or 1
        seconds = rounds * (plan["route_length_m"] / (cfg["cruise_m_s"] or 1) + _STOP_S * len(plan["waypoints"]))
        photos = rounds * len(plan["checkpoints"])
        span = f"约 {seconds / 60:.1f} 分钟录像"
    else:
        seconds, photos = 60, 0
    size = Counter({".": 0})
    for camera in select(cfg["camera_rig"], cfg["sensors"]).values():
        down = camera["role"] == "navigation"
        outputs = camera["outputs"]
        if not down and not any(outputs[key] for key in ("record", "snapshot", "preview", "ros", "stream")):
            continue
        jpeg = camera["width"] * camera["height"] * _JPEG_BPP[cfg["video"]["backend"]]
        frames = seconds * camera["fps"]
        if cfg["inspection"] and outputs["record"]:
            size["."] += frames * jpeg if outputs["codec"] == "mjpeg" else seconds * outputs["bitrate_bps"] / 8
        if transient_jpeg(cfg["rig_retention"], camera):
            frames = photos if down or outputs["snapshot"] else 0
        if down and plan:
            frames += _NAV_S * camera["fps"]
        size["frames" if down else "rig_frames"] += frames * jpeg
    return span, size


def _volume(path):
    """Read the actual filesystem without creating the run or its archive directories."""
    while not path.exists() and path != path.parent:
        path = path.parent
    return path.stat().st_dev, shutil.disk_usage(path).free


def _space(size):
    return f"{size / 2**30:.2f} GiB" if size >= 2**30 else f"{size / 2**20:.2f} MiB"


def storage_summary(spec, output=None, *, manual=False):
    """Group all destinations on each device so shared archive mounts count free space once."""
    span, sizes = _payload(spec, manual)
    root = Path(output or spec.get("path") or ROOT / "visual_simulation/local/runs").expanduser()
    volumes = {}
    content = "原片与录像" if spec["experiment"]["inspection"] else "原片"
    lines = [f"{content}估算 · {span} · 日志与分卷另计"]
    for folder, size in sizes.items():
        name = "记录" if folder == "." else folder
        try:
            device, free = _volume(root / folder)
        except OSError as exc:
            lines.append(f"{name} 预计 {_space(size)}，可用空间未知 · {exc}")
            continue
        entry = volumes.setdefault(device, {"names": [], "size": 0, "free": free})
        entry["names"].append(name)
        entry["size"] += size
    for entry in volumes.values():
        need, free = entry["size"], entry["free"]
        warning = " · 预计空间不足" if need > free else ""
        lines.append(f"{'+'.join(entry['names'])} 约 {_space(need)}，可用 {_space(free)}{warning}")
    return "\n".join(lines)


def capture_line(row, *, final=False):
    """Summarize one sampled row or the settled per-camera counters."""
    cameras = (row or {}).get("cameras")
    if not cameras:
        return ""
    keys = ("peak", "archive_peak", "missing") if final else ("inflight", "archive", "missing")
    label = "在途峰值/待写峰值/缺失" if final else "在途/待写/累计缺失"
    values = [f"{name} " + "/".join(str(data.get(k, "—")) for k in keys) for name, data in cameras.items()]
    return f"{label}（帧） " + " · ".join(values)


def capture_summary(record):
    """Older records may have terminal statistics but no live samples."""
    if settled := record.manifest.get("rig_capture"):
        return capture_line(settled, final=True)
    rows = record.streams.get("capture_status")
    return capture_line(rows[-1]) if rows else ""
