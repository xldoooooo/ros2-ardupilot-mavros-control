"""Per-volume estimates, live station reservations and capture counters."""

import math
import shutil
import threading
import time
from collections import Counter
from contextlib import ExitStack, contextmanager
from heapq import nlargest
from itertools import pairwise
from pathlib import Path

from .recording import ROOT
from .ue.StrawberrySim.Source import storage_guard

# Upper ends rounded up from the two full-site 04 JPEG archive indices, in bytes per pixel.
_JPEG_BPP = {"egl": .19, "ue": .40}
# At 1 m/s, the two routes spent about 3.45 extra seconds per waypoint.
_STOP_S = 3.45
_NAV_S = 19  # The downcam ran 558–559 extra frames at 30 Hz outside the video.
_LOG_BYTES = 64 * 2**20  # Minimum per-record allowance for metadata, logs and indices.
_MANUAL_S = 30 * 60  # Allow a full-site session when a manual route has no end time.
# Timed SITL (42 s) wrote 24.2 MiB of timeline and 5.4 MiB of BIN + logs.
# Round each rate up for the 400 Hz Odin/FDM feed and successive flights in one session.
_TIMELINE_RATE = 2**20
_LOG_RATE = 256 * 1024
# Three-camera checkpoints used ~171 MiB beyond the videos and JPEGs in 117 s.
_RIG_RATE = 2**20  # Exposure indices, labels and diagnostics above the common rate.
_CHECK_S = 15  # Inspect only the session's own files, off the receipt and Qt threads.
_CLOSE_S = 120  # Protected LAND observation, both 50 s waits and the capture queue tail.


def _flight_seconds(spec):
    """Include fixed holds and repeated sorties even without a camera or an inspection plan."""
    cfg, scene = spec["experiment"], spec["scene"]
    plan = scene.get("inspection_plan") if cfg["inspection"] else None
    points = (plan or scene).get("waypoints", [])
    if plan:
        length = plan["route_length_m"]
    else:
        positions = [(0, 0, 0)] + [(p["x"], p["y"], p["z"]) for p in points]
        length = sum(math.dist(a, b) for a, b in pairwise(positions))
    seconds = _NAV_S + length / (cfg["cruise_m_s"] or 1) + _STOP_S * len(points) + cfg["baseline_hold_s"]
    if cfg.get("timed_calibration"):
        seconds += 5 * sum(p.get("tag_id") is not None for p in points)
    return max(60, seconds) * (len(cfg["inspection_rounds"]) or 1)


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
    if cfg["shared_recording"]:
        # The independent downcam muxer copies full JPEG packets into Matroska.
        size["downcam"], rates["downcam"] = size["frames"], rates["frames"]
    if cfg["inspection"]:
        from .cameras.schema import OUTPUTS

        rates["."] = OUTPUTS["bitrate_bps"] / 8
        size["."] = seconds * rates["."]
    if png:
        span += "，PNG 按未压缩像素量"
    elif video["backend"] == "opencv":
        span += "，JPEG 参照 EGL"
    return span, size, rates


def _payload(spec, manual):
    """Estimate one recording, separating continuous telemetry from optional media."""
    cfg = spec["experiment"]
    sitl = spec.get("mode") == "sitl"
    seconds = _MANUAL_S if manual else 60
    if sitl and not manual:
        seconds = _flight_seconds(spec)
    span = ("手动时长未定，按待机及飞行" if manual else "按持续记录") + f" {seconds/60:.2f} 分钟"
    if cfg["video"]["backend"] == "none":
        size, rates = {}, {}
    elif cfg["camera_rig"]:
        span, size, rates = _rig(spec, manual, span, seconds)
    else:
        span, size, rates = _single(spec, span, seconds)
    if sitl:
        rate = _TIMELINE_RATE + _LOG_RATE + (_RIG_RATE if cfg["camera_rig"] else 0)
        rates["."] = rates.get(".", 0) + rate
        size["."] = size.get(".", 0) + seconds * rate
        if cfg.get("native_planner"):
            lidar = spec["scene"]["world"]["lidar"]
            rays = math.prod(math.ceil(fov / lidar["step_deg"]) + 1 for fov in lidar["fov_deg"])
            # Each scan retains XYZ float32 and a NumPy header, rounded up to filesystem blocks.
            rates["scans"] = math.ceil((12 * rays + 128) / 4096) * 4096 * lidar["hz"]
            # Budget a new 60 s path at each 5 Hz refresh (0.1 s samples), even though repeats share files.
            rates["scans"] += 8192 * 5
            size["scans"] = seconds * rates["scans"]
    return span, size, rates


def _rig(spec, manual, span, seconds):
    """Estimate archive retention and recording windows only for a selected assembly."""
    from .cameras.schema import select
    from .inspection_media.handoff import transient_jpeg

    cfg = spec["experiment"]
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
        if down and cfg["shared_recording"]:
            size["downcam"], rates["downcam"] = frames * jpeg, fps * jpeg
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
        # Navigation frames persist outside an active media recording, including standby.
        if cfg["inspection"] and not manual and transient_jpeg(retention, camera):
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
        entry = volumes.setdefault(device, {"path": root / folder, "paths": [], "names": [],
                                            "size": 0, "rate": 0, "free": free})
        entry["paths"].append(root / folder)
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


class _SessionBudget:
    """Only the background monitor scans directories or acquires additional reservations."""

    def __init__(self, volumes, leases, archive_logs):
        self.volumes, self.leases, self.archive_logs = volumes, leases, archive_logs
        self.started = time.monotonic()
        self.until = self.started + _MANUAL_S
        self.error = ""
        self.wake = threading.Event()
        self.closed = False
        self.thread = threading.Thread(target=self.monitor, name="sitl-storage", daemon=True)

    def check(self, *, next_round=False):
        """Check granted headroom even if the monitor is stuck in a disk or ledger call."""
        if self.error:
            raise ValueError(self.error)
        remaining = self.until - time.monotonic()
        if next_round:
            self.wake.set()
        # A new sortie needs headroom beyond the protected shutdown interval.
        if remaining < _CLOSE_S * (2 if next_round else 1):
            raise ValueError("仿真剩余预留仅供收尾，不能继续写入")

    def refresh(self):
        """Recount live files, including staging, and keep a protected stop window per drive."""
        now = time.monotonic()
        extensions = {}
        until = math.inf
        for device, entry in self.volumes.items():
            used, spare = storage_guard.usage(entry["paths"], device)
            recording = "记录" in entry["names"]
            pending = 0
            if self.archive_logs and recording:
                # The rig's SITL and ROS logs live in private tmpfs until Stack.archive().
                pending = (now - self.started) * _LOG_RATE
            # Recount after temporary files disappear. A single archive flush is not a sustained rate.
            rate = max(entry["rate"], (used + pending) / max(_CHECK_S, now - self.started))
            if not rate:
                continue
            closing = pending + rate * _CLOSE_S + (_LOG_BYTES if recording else 0)
            if spare < closing * 1.25:
                raise ValueError(f"盘余接近保底，仅可收尾 · {entry['path']}")
            # Keep the initial 64 MiB allowance and guard's 25% margin outside the writing budget.
            remaining = entry["size"] - used - pending
            needed = rate * (2 * _CLOSE_S + _CHECK_S)
            if remaining < needed:
                # A slow ledger transaction must not leave stale headroom visible to takeoff.
                self.until = min(self.until, now + remaining / rate)
                extra = max(entry["rate"] * _MANUAL_S, needed - remaining)
                extensions[device] = extra
                remaining += extra
            until = min(until, now + remaining / rate)
        if extensions:
            requests = [(self.volumes[device]["path"], n) for device, n in extensions.items()]
            self.leases.enter_context(storage_guard.reserve(requests))
            for device, amount in extensions.items():
                self.volumes[device]["size"] += amount
        self.until = until

    def monitor(self):
        while True:
            self.wake.wait(_CHECK_S)
            self.wake.clear()
            if self.closed:
                return
            try:
                self.refresh()
            except (OSError, RuntimeError, ValueError) as exc:
                self.error = f"仿真容量复核失败，停止新增写入并收尾 · {exc}"
                return


@contextmanager
def session_storage(spec, output):
    """Hold the initial and all incremental grants through the worker's final archive."""
    estimate = storage_estimate(spec, output, manual=True)
    with ExitStack() as leases:
        leases.enter_context(storage_guard.reserve(writes([estimate])))
        budget = _SessionBudget(estimate[1], leases, bool(spec["experiment"]["camera_rig"]))
        budget.thread.start()
        try:
            yield budget
        finally:
            budget.closed = True
            budget.wake.set()
            budget.thread.join()


def _available(need, free):
    warning = " · 全程留存预计空间不足" if need > free else ""
    return f"可用 {_space(free)}{warning}"


def storage_summary(spec, output=None, *, manual=False):
    """Group all destinations on each device so shared archive mounts count free space once."""
    span, volumes, issues = storage_estimate(spec, output, manual=manual)
    cfg = spec["experiment"]
    content = "BIN、日志和时间线" if spec.get("mode") == "sitl" else ""
    if cfg.get("native_planner"):
        content += "、点云与执行路径"
    if cfg["video"]["backend"] != "none":
        media = "原片与录像" if cfg["inspection"] or cfg["shared_recording"] else "原片"
        content = f"{content}、{media}" if content else media
    lines = [f"{content}估算 · {span} · 记录盘另计 {_space(_LOG_BYTES)} 收尾空间，各盘另留 25% 余量", *issues]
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
        return "批次估算 · 无新增记录"
    volumes, unknown = {}, 0
    for _, case, issues in estimates:
        unknown += len(issues)
        for device, entry in case.items():
            volumes.setdefault(device, []).append(entry)
    active = min(jobs, len(estimates))
    lines = [f"批次估算 · 新增 {len(estimates)} 例，最多 {active} 例并行 · 按各例仿真时长和持续写入量估算，收尾与分卷另计"]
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
