"""Offline evidence on the recorded clock. Only display traces are decimated."""

import os
from array import array
from bisect import bisect_left
from collections import Counter, defaultdict, deque
from concurrent.futures import ThreadPoolExecutor
from contextvars import copy_context
from dataclasses import dataclass
from itertools import pairwise
from math import isfinite
from pathlib import Path

import numpy as np

from ..camera_rig import ExposureClock
from ..inspection_media.handoff import jpeg_receipt, navigation_allowed, transient_jpeg, video_packet
from ..inspection_media.rig_video import frame_path
from ..metrics import MAX_ALIGNMENT_S
from ..recording import sha256
from ..replay import exposure_time_matches
from ..report import _lines, _link, _sparse
from ..review_inputs import LEGACY_FRAME_FIELDS, indexed, review_streams, shared_input


def rows_of(path, issues, keys=()):
    """Keep a damaged index's readable prefix and report any unverified rows."""
    count = 0
    try:
        cached = indexed(path)
        source = (row for _, row in cached) if cached is not None else _lines(path)
        for count, row in enumerate(source, 1):
            if not isinstance(row, dict) or any(key not in row for key in keys):
                issues.append(f"{path.name} 第 {count} 行缺少必要字段")
                continue
            yield row
    except (ValueError, OSError):
        issues.append(f"{path.name} 从第 {count + 1} 行起无法读取")


def distribution(items):
    """Keep the time of the observed maximum alongside full-sample percentiles."""
    values, times = array("d"), array("d")
    for t, value in items:
        if value is not None and isfinite(value):
            values.append(value)
            times.append(t if t is not None else float("nan"))
    if not values:
        return None
    data = np.frombuffer(values)
    when = times[int(data.argmax())]
    p50, p95, p99 = np.percentile(data, [50, 95, 99])
    return {
        "samples": len(data),
        "median": p50,
        "p95": p95,
        "p99": p99,
        "max": float(data.max()),
        "at": when if isfinite(when) else None,
    }


def timeline(path, legacy, positions):
    """Read control periods at full rate. Skip large unused ROS diagnostic streams."""
    periods, down, truth, drops = [], [], [], []
    changes = []
    last_state = None
    names = {"control", "truth", "events", "status"}
    if legacy:
        names.update(("frames", "drops"))
    for row in review_streams(path, names):
        stream, t = row["stream"], row["t"]
        if stream == "control" and row.get("dt_s") is not None:
            periods.append((t, row["dt_s"] * 1000))
        elif stream == "truth":
            # Keep the exact vehicle position only for requested FDM samples.
            key = (t, row.get("seq"), row.get("source_s"), row.get("stamp_ns"))
            if key in positions:
                positions[key] = [round(v, 6) for v in row["pose"][:3]]
            # A 20 Hz map preview avoids retaining hundreds of thousands of poses.
            if not truth or t - truth[-1][0] >= 0.05:
                truth.append([t, *row["pose"][:3]])
            last = [t, *row["pose"][:3]]
        elif stream == "frames" and legacy:
            down.append({k: row.get(k) for k in LEGACY_FRAME_FIELDS})
        elif stream == "drops" and legacy:
            drops.append({"t": t, "camera_id": "down", "seq": row.get("frame"), "reason": row.get("reason")})
        elif stream == "events" and row.get("stage") == "submitted":
            changes.append({k: row.get(k) for k in ("t", "stage", "profile", "ticket", "plan_hash")})
        elif stream == "status":
            state = {
                k: row.get(k)
                for k in (
                    "armed",
                    "on_ground",
                    "locked",
                    "strategy",
                    "locked_generator",
                    "locked_tracker",
                    "failsafe",
                )
            }
            if state != last_state:
                changes.append({"t": t, "stage": "status", **state})
                last_state = state
    if truth:
        if last != truth[-1]:
            truth.append(last)
        truth.sort()
    trace = [[round(v, 4) for v in row] for row in _sparse(truth, 6000)]
    return trace, distribution(periods), down, drops, changes


def usage(profile, manifest, warnings):
    """Use only samples inside the run. Host counters cover the entire graphics card."""
    start, end = manifest.get("started_ns"), manifest.get("finished_ns")
    if not (profile and start and end) or profile.is_symlink():
        return {}
    samples = defaultdict(list)
    for row in rows_of(profile, warnings, ("unix_ns",)):
        if not start <= row.get("unix_ns", 0) <= end:
            continue
        for name in ("cpu_pct", "rss_mib", "gpu_pct", "gpu_mib", "write_mib_s", "host_cpu_pct"):
            samples[name].append(((row["unix_ns"] - start) * 1e-9, row.get(name)))
    return {name: distribution(values) for name, values in samples.items()}


def local_file(root, name, suffixes=()):
    """Do not expose absolute paths, external URLs or links outside a recording."""
    if not isinstance(name, str) or not name or Path(name).is_absolute():
        return None
    path = (root / name).resolve()
    if not path.is_relative_to(root) or (suffixes and path.suffix.lower() not in suffixes):
        return None
    return path if path.is_file() else None


def _jpeg_error(path, digest, width, height):
    """Read and fully decode one local image. Never return its pixels to the queue."""
    import cv2

    if not digest or sha256(path) != digest:
        return "原片摘要缺失或不符"
    data = shared_input(path)
    if data and data.jpeg_shapes.get(digest) == (width, height):
        return None
    decoded = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    if decoded is None or decoded.shape[:2] != (height, width):
        return "原片解码或尺寸异常"
    if data:
        data.guard(path.absolute())
        data.jpeg_shapes[digest] = (width, height)
    return None


def check_original(root, name, digest, width, height, verify):
    """Optionally check original JPEG bytes and dimensions without saving any conversion."""
    path = local_file(root, name, (".jpg", ".jpeg"))
    if path is None:
        return None, "原片缺失或路径越界"
    if verify and (error := _jpeg_error(path, digest, width, height)):
        return None, error
    return path, None


def _workers():
    """Respect CPU affinity. Sixteen active grayscale decodes use about 32 MiB at 2 MP."""
    available = len(os.sched_getaffinity(0)) if hasattr(os, "sched_getaffinity") else os.cpu_count() or 1
    return min(16, available)


def checked_frames(records, verify):
    """Check local files concurrently, releasing results and exceptions in input order."""
    if not verify:
        for key, cap, _, _ in records:
            yield key, cap
        return

    workers = _workers()
    pending = deque()

    def take():
        key, cap, future = pending.popleft()
        if future is not None and (error := future.result()):
            cap.path, cap.error = None, error
        return key, cap

    # Executor.map on Python 3.12 would submit an entire multi-hour flight up front.
    with ThreadPoolExecutor(max_workers=workers, thread_name_prefix="jpeg-review") as pool:
        rows = iter(records)
        while True:
            try:
                key, cap, path, spec = next(rows)
            except StopIteration:
                break
            except Exception:
                # A later malformed row must not hide an earlier worker's exception.
                while pending:
                    yield take()
                raise
            job = None
            if path is not None:
                job = pool.submit(copy_context().run, _jpeg_error, path, cap.digest, spec["width"], spec["height"])
            pending.append((key, cap, job))
            if len(pending) >= 2 * workers:
                yield take()
        while pending:
            yield take()


@dataclass(slots=True)
class Exposure:
    """A single requested image. No projection or visibility truth is needed here."""

    t: float
    ns: int
    seq: int
    frame: int
    path: str | None
    error: str | None
    latency_ms: float | None
    depth: int | None
    arrival_ns: int | None
    session: str = ""
    digest: str | None = None
    pts_ms: int | None = None
    video: str | None = None
    sample_delta_ms: float | None = None
    saved_ms: float | None = None
    retained_event: bool = False
    checkpoint_bytes: int | None = None
    source_s: float | None = None
    source_ns: int | None = None
    sample_ns: int | None = None
    segments: list | None = None
    archive: str | None = None
    restore_path: str | None = None
    packet: tuple = ()
    navigation_only: bool = False

    def source(self):
        """Identify one recorded FDM sample across all lenses, independent of delivery order."""
        return self.t, self.frame, self.source_s, self.sample_ns

    def matches(self, row):
        """Both event JPEGs and video samples must identify the same recorded exposure."""
        return (not self.error and not self.navigation_only
                and self.seq == row.get("seq") and self.session == row.get("session_id")
                and self.ns == row.get("exposure_ns") and self.digest == row.get("sha256")
                and video_packet(row, bool(self.packet)) == self.packet
                and (not self.packet or self.checkpoint_bytes == row.get("jpeg_bytes"))
                and self.source() == tuple(row.get(k) for k in ("t", "frame", "source_s", "sample_ns"))
                and self.source_ns == row.get("source_ns") and exposure_time_matches(row, None))

    def preview(self, t):
        """Publish the identity and relative path of this image, never its pixel data."""
        if self.navigation_only:
            return {"seq": self.seq, "frame": self.frame, "error": self.error or "录像窗外仅留灰度摘要，无可预览图像"}
        row = {
            "seq": self.seq,
            "frame": self.frame,
            "path": self.path,
            "error": self.error,
            "latency": self.latency_ms,
            "delta": round(1000 * (self.t - t), 4),
            "pts": self.pts_ms,
            "video": self.video,
            "source_s": self.source_s,
            "segments": self.segments,
        }
        if self.archive:
            row.update(archive=self.archive, restore_path=self.restore_path, sha256=self.digest)
        return row


def _candidates(root, output, specs, digest, session_id, retention, issues, archived, origin, originals, ranges):
    """Resolve exposure identities, local paths and archive registrations in log order."""
    clock = ExposureClock(specs)
    required = ("camera_id", "session_id", "exposure_ns", "seq", "t", "status", "frame")
    for row in rows_of(root / "exposures.jsonl", issues, required):
        key = row["camera_id"]
        spec = specs.get(key)
        session = row["session_id"]
        ns, t = row["exposure_ns"], row["t"]
        error, path, external, file = None, None, None, None
        seq = row["seq"]
        mode = row.get("retention", "full")
        navigation = mode == "navigation"
        clipped = mode not in ("navigation", "full")
        packet = () if navigation else video_packet(row, ranges is not None and clipped)
        if not session_id and spec and row.get("rig_hash") == digest:
            session_id = session  # A legacy capture must still have one consistent acquisition clock.
        if not spec or row.get("rig_hash") != digest or not session or (session_id and session_id != session):
            error = "相机、会话或装配摘要不符"
        elif type(seq) is not int or seq < 0 or clock.time_ns(key, seq) != ns or not exposure_time_matches(row, origin):
            error = "曝光序号与时钟不符"
        elif row["status"] != "ok":
            error = row.get("reason") or "未交付"
        elif row.get("missed") or row.get("lost"):
            error = "源端记录丢失或错过曝光"
        elif navigation and (retention != "checkpoints" or not navigation_allowed(row, ranges)):
            error = "下视灰度摘要、录像区间或留存策略不符"
        elif packet is None:
            error = "录像编码或 H.264 回执不符"
        elif not navigation and not packet and not row.get("sha256"):
            error = "曝光原片摘要缺失"
        elif clipped and (mode != retention or not transient_jpeg(mode, spec)):
            error = "曝光与录像原片保留策略不符"
        elif mode == "checkpoints" and not packet and not jpeg_receipt(row):
            error = "检查点留存缺少有效的 JPEG 字节数或摘要"
        elif (row.get("width"), row.get("height")) != (spec["width"], spec["height"]):
            error = "相机尺寸不符"
        else:
            if row.get("path") != frame_path(spec, seq):
                error = "原片路径与相机或序号不符"
            elif mode == "full":
                file, error = check_original(
                    root, row.get("path"), row.get("sha256"), spec["width"], spec["height"], False
                )
                if file:
                    path = _link(file, output)
                elif archived and row["path"] in archived:
                    # A damaged local original, symlink or directory must never be
                    # disguised as an off-host JPEG, even with a valid archive entry.
                    target = root / row["path"]
                    original = archived[row["path"]]
                    if (
                        not target.exists()
                        and not target.is_symlink()
                        and target.resolve() == target
                        and session == session_id
                        and (original.camera_id, original.seq, original.sha256) == (key, seq, row["sha256"])
                    ):
                        if originals is not None:
                            originals.require(root, original.path, key, seq, original.sha256, row.get("jpeg_bytes"))
                        external, error = original, None
        cap = Exposure(
            t,
            ns,
            row["seq"],
            row["frame"],
            path,
            error,
            None if row.get("latency_s") is None else 1000 * row["latency_s"],
            row.get("queued"),
            row.get("arrival_ns"),
            session,
            row.get("sha256"),
        )
        cap.retained_event = clipped
        cap.navigation_only = navigation
        if mode == "checkpoints" and not error:
            cap.checkpoint_bytes = row["jpeg_bytes"]
            cap.packet = packet
        if external:
            cap.archive, cap.restore_path = external.archive, external.path
        cap.source_s = row.get("source_s")
        cap.source_ns = row.get("source_ns")
        cap.sample_ns = row.get("sample_ns")
        if row.get("sample_delta_ns") is not None:
            cap.sample_delta_ms = row["sample_delta_ns"] / 1e6
        if row.get("saved_ns") is not None and row.get("sample_ns") is not None:
            cap.saved_ms = (row["saved_ns"] - row["sample_ns"]) / 1e6
        if file is not None and originals is not None and originals.has_local(root, row):
            file = None  # Keep the visible link. Only the redundant decode job is omitted.
        yield key, cap, file, spec


def exposures(root, output, specs, digest, session_id, verify, retention, issues, archived=None, *,
              origin=None, originals=None, ranges=None):
    """Validate identities before joining channels; ambiguity cannot pick a winning file."""
    cameras = {key: [] for key in specs}
    sessions = {}
    rows = _candidates(root, output, specs, digest, session_id, retention, issues, archived, origin, originals, ranges)
    for key, cap in checked_frames(rows, verify):
        stamps, serials = sessions.setdefault((cap.session, key), ({}, {}))
        for index, identity in ((stamps, cap.ns), (serials, cap.seq)):
            other = index.setdefault(identity, cap)
            if other is not cap:
                cap.error = other.error = "曝光或序号重复"
                cap.path = other.path = None
        cameras.setdefault(key, []).append(cap)
    return cameras


def camera_stats(captures):
    """Separate host receive intervals, exposure cadence and measured end-to-end lag."""
    arrivals = sorted((r for r in captures if r.arrival_ns is not None and not r.error), key=lambda r: r.arrival_ns)
    ordered = sorted((r for r in captures if not r.error), key=lambda r: r.t)
    navigation = sum(r.navigation_only for r in ordered)
    intervals = [
        (b.t, (b.arrival_ns - a.arrival_ns) / 1e6) for a, b in pairwise(arrivals) if a.session == b.session
    ]
    source = [(b.t, (b.ns - a.ns) / 1e6) for a, b in pairwise(ordered) if a.session == b.session]
    latest = {}
    out_of_order = 0
    for row in arrivals:
        previous = latest.get(row.session, -1)
        out_of_order += row.seq < previous
        latest[row.session] = max(previous, row.seq)
    return {
        "indexed": len(captures),
        "available": len(ordered) - navigation,
        "navigation_only": navigation,
        "originals": sum(bool(row.path) for row in ordered),
        "errors": dict(Counter(row.error for row in captures if row.error)),
        "out_of_order": out_of_order if arrivals else None,
        "fps": 1000 * len(intervals) / sum(v for _, v in intervals)
        if intervals and any(v for _, v in intervals)
        else None,
        "source_hz": 1000 * len(source) / sum(v for _, v in source)
        if source and any(v for _, v in source)
        else None,
        "latency_ms": distribution((r.t, r.latency_ms) for r in ordered),
        "sample_delta_ms": distribution((r.t, r.sample_delta_ms) for r in ordered),
        "saved_ms": distribution((r.t, r.saved_ms) for r in ordered),
        "interval_ms": distribution(intervals),
        "source_ms": distribution(source),
        "queued": distribution((r.t, r.depth) for r in captures),
    }


def group_exposures(cameras, legacy):
    """Join v2 by exact session and nanosecond. Legacy lenses keep separate clocks."""
    if not legacy:
        joined = {}
        for camera, rows in cameras.items():
            for row in rows:
                group = joined.setdefault((row.session, row.ns), {})
                group[camera] = row
        result = []
        for (_, ns), group in joined.items():
            t = min(r.t for r in group.values())
            if len({r.source() for r in group.values() if not r.error}) > 1:
                for row in group.values():
                    row.error, row.path = "同刻源帧不一致", None
            result.append((t, ns, group))
        return sorted(result, key=lambda r: r[0])

    down = sorted(cameras.get("down", []), key=lambda r: r.t)
    side = sorted(cameras.get("gimbal", []), key=lambda r: r.t)
    if not down or not side:
        return [(r.t, None, {"down" if down else "gimbal": r}) for r in down or side]
    # Only legacy display permits a neighbour. Keep delta visible and never use it as evidence.
    result = []
    for row in down:
        i = bisect_left(side, row.t, key=lambda r: r.t)
        nearest = min(side[max(0, i - 1) : i + 1], key=lambda r: abs(r.t - row.t))
        group = {"down": row}
        if side[0].t <= row.t <= side[-1].t and abs(nearest.t - row.t) <= MAX_ALIGNMENT_S:
            group["gimbal"] = nearest
        result.append((row.t, None, group))
    # A click on an original photo must land exactly on its independent exposure.
    for row in side:
        if row.path:
            i = bisect_left(down, row.t, key=lambda r: r.t)
            nearest = min(down[max(0, i - 1) : i + 1], key=lambda r: abs(r.t - row.t))
            group = {"gimbal": row}
            if abs(nearest.t - row.t) <= MAX_ALIGNMENT_S:
                group["down"] = nearest
            result.append((row.t, None, group))
    return sorted(result, key=lambda r: r[0])
