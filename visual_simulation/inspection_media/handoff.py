"""Track scheduled rig exposures across out-of-order delivery and the recording gate.

Descriptors can carry immutable JPEGs ahead of disk completion. No video encoder,
disk read, socket operation or photo ACK can block the simulation here.
"""

import math
import re
import threading
from collections import Counter
from itertools import combinations

# Keep the real-time work limit independent of storage. The measured full-site
# writeback stall filled 150 slots and rejected another 167 JPEGs at 30 Hz.
RENDER_BUFFER_S = .25
ARCHIVE_BUFFER_S = 15


def transient_jpeg(mode, camera):
    """Only inside a recording window. The events policy always keeps navigation."""
    return camera["outputs"]["record"] and (
        mode == "checkpoints" or (mode == "events" and camera["role"] != "navigation"))


def jpeg_receipt(row):
    """Check the minimum evidence for an exposure without a permanent JPEG."""
    digest, size = row.get("sha256"), row.get("jpeg_bytes")
    return (isinstance(digest, str) and re.fullmatch("[0-9a-f]{64}", digest) is not None
            and type(size) is int and size > 0)


def navigation_receipt(row):
    """A gray-only sample is never a recording packet, a stored JPEG or a photograph."""
    width, height = row.get("width"), row.get("height")
    digest = row.get("gray_sha256")
    return (row.get("encoding") == "mono8" and row.get("retention") == "navigation"
            and type(width) is int and width > 0 and type(height) is int and height > 0
            and type(row.get("gray_bytes")) is int and row["gray_bytes"] == width * height
            and isinstance(digest, str) and re.fullmatch("[0-9a-f]{64}", digest) is not None
            and type(row.get("jpeg_bytes")) is int and row["jpeg_bytes"] == 0
            and "sha256" in row and row["sha256"] is None
            and not any(k in row for k in ("h264_sha256", "h264_bytes", "keyframe", "volume")))


def video_receipt(row):
    """A direct H.264 packet may carry a capture JPEG or an explicit no-JPEG pair."""
    digest, size = row.get("h264_sha256"), row.get("h264_bytes")
    empty = (type(row.get("jpeg_bytes")) is int and row["jpeg_bytes"] == 0
             and "sha256" in row and row["sha256"] is None)
    return (row.get("retention") == "checkpoints" and row.get("encoding") == "h264"
            and isinstance(digest, str) and re.fullmatch("[0-9a-f]{64}", digest) is not None
            and type(size) is int and size > 0 and type(row.get("keyframe")) is bool
            and (empty or jpeg_receipt(row)))


def direct_video(cfg, summary):
    """Allow JPEG-free frames only when both the experiment and the recording opted in."""
    direct = cfg.get("rig_video") == "nvenc"
    if direct != (summary.get("rig_video") == "nvenc"):
        raise ValueError("直通录像配置与录像清单不符")
    if direct and (cfg.get("video", {}).get("backend") not in ("egl", "ue") or cfg.get("inspection") is not True
                   or cfg.get("shared_camera") is not True or cfg.get("rig_retention") != "checkpoints"
                   or summary.get("rig_retention") != "checkpoints"):
        raise ValueError("直通录像需要 EGL 或 UE、共享下视和 checkpoints 巡检录像")
    return direct


def video_packet(row, direct):
    """Return the Annex B identity, an empty tuple for JPEG, or None on a mode mismatch."""
    if direct:
        if video_receipt(row):
            return row["h264_sha256"], row["h264_bytes"], row["keyframe"]
    elif (row.get("encoding") not in ("h264", "mono8") and "h264_sha256" not in row
          and "h264_bytes" not in row and "keyframe" not in row):
        return ()
    return None


def video_totals(item, direct, size):
    """Compare pre-mux byte counts only with Annex B receipts, never with MP4 size."""
    if not direct:
        return not item.get("direct_video")
    return (item.get("direct_video") is True and item.get("codec") == "h264"
            and item.get("encoder") == "h264_nvenc" and type(item.get("h264_bytes")) is int
            and item["h264_bytes"] == size)


def navigation_ranges(cfg, summaries, cameras):
    """Bind all closed recording intervals to this flight's one navigation clock."""
    windows = []
    name = None
    for summary in summaries:
        if not direct_video(cfg, summary):
            continue
        if name is None:
            name, = (key for key, camera in cameras.items() if camera["role"] == "navigation")
        track = summary.get("per_camera", {}).get(name, {})
        first, last = track.get("first_seq"), track.get("last_seq")
        if (type(first) is not int or type(last) is not int or not 0 <= first <= last
                or (windows and first <= windows[-1][1]) or track.get("expected") != last - first + 1):
            raise ValueError("下视录像序号边界、轮次或应收数量不符")
        windows.append((first, last))
    if not windows and cfg.get("rig_video") == "nvenc":
        raise ValueError("直通录像缺少下视录像序号区间")
    return (name, windows) if windows else None


def navigation_allowed(row, ranges):
    """A gray digest is never a photo or a substitute for any requested movie frame."""
    seq = row.get("seq")
    return (ranges is not None and row.get("camera_id") == ranges[0]
            and type(seq) is int and seq >= 0 and navigation_receipt(row)
            and not any(first <= seq <= last for first, last in ranges[1]))


def photo_receipts_match(points, reported, *, abort):
    """A flight abort may clear pending 09 reports while captured images finish ingestion."""
    return (len(set(points)) == len(points)
            and list(reported) == [p for p in points if not abort or p in reported])


def render_capacity(camera):
    """Bound outstanding render work, including configured delivery delays."""
    effects = camera["effects"]
    span = RENDER_BUFFER_S + effects["delay_s"] + effects["jitter_s"]
    return max(4, math.ceil(camera["fps"] * span))


def archive_capacity(camera):
    """Keep the same bounded writeback interval at both 30 and 60 Hz."""
    return math.ceil(camera["fps"] * ARCHIVE_BUFFER_S)


def check_sync(cameras):
    """Reject required capture pairs whose exposure times can never agree."""
    from ..cameras.exposure import ExposureClock

    paired = {name: c for name, c in cameras.items()
              if c["required"] and (c["outputs"]["snapshot"] or c["role"] == "navigation")}
    clock = ExposureClock(paired)
    for a, b in combinations(paired, 2):
        ta, na, da = clock.periods[a]
        tb, nb, db = clock.periods[b]
        # In units of 1/(da*db) ns every relative instant is a phase difference
        # plus a multiple of step. Two rounded timestamps can close at most 1 ns.
        unit = da * db
        step = math.gcd(na * db, nb * da)
        offset = abs(ta - tb) * unit
        gap = offset % step
        if min(gap, step - gap) > unit or (na == nb and da == db and 0 < abs(ta - tb) < na // da):
            raise ValueError(f"{a} 与 {b} 无法同刻曝光，请核对必需路的 fps 和 phase_ns")
    return set(paired)


class Handoff:
    """Keep independent clocks, reorder buffers and loss accounting for one sortie."""

    def __init__(self, cameras, rig_hash, post):
        self.rig_hash, self.post = rig_hash, post
        self.lock = threading.Lock()
        self.session = None
        self.error = None
        self.pending = {}
        self.stats = {}
        for name, camera in cameras.items():
            if not any(camera["outputs"][key] for key in ("record", "snapshot")):
                continue
            self.pending[name] = {}
            # One active write and one reservation before admission. A full
            # disk queue must not evict an older, still valid in-flight frame.
            limit = archive_capacity(camera) + render_capacity(camera) + 2
            self.stats[name] = {"expected": 0, "received": 0, "posted": 0, "duplicates": 0, "wrong_route": 0,
                                "pending_capacity": limit,
                                "out_of_order": 0, "pending_peak": 0, "first_seq": None, "last_seq": None,
                                "required": camera["required"], "losses": Counter()}

    def expect(self, row):
        """Register source slots at schedule time, including the first and last."""
        name, seq = row["camera_id"], row["seq"]
        if name not in self.pending:
            self.error = f"未配置的媒体相机 {name}"
            return
        with self.lock:
            self.session = self.session or row.get("session_id")
            pending, stats = self.pending[name], self.stats[name]
            previous = stats["last_seq"]
            if previous is None:
                stats["first_seq"] = seq
            elif seq <= previous:
                stats["duplicates"] += 1
                return
            elif seq > previous + 1:
                gap = seq - previous - 1
                stats["expected"] += gap
                stats["losses"]["source_gap"] += gap
            stats["last_seq"] = seq
            stats["expected"] += 1
            if len(pending) >= stats["pending_capacity"]:
                stats["losses"]["reorder_full"] += 1
                del pending[next(iter(pending))]
                self._flush(pending, stats)
            pending[seq] = [row["exposure_ns"], row["sample_ns"], row["frame"], None]
            stats["pending_peak"] = max(stats["pending_peak"], len(pending))

    def receive(self, row, reason=None):
        """Match identity before releasing only the ordered prefix of this lane."""
        name, seq = row["camera_id"], row["seq"]
        if name not in self.pending:
            self.error = f"未配置的媒体相机 {name}"
            return
        with self.lock:
            pending, stats = self.pending[name], self.stats[name]
            slot = pending.get(seq)
            if not slot or slot[-1] is not None:
                stats["duplicates"] += 1
                return
            if (not row.get("session_id") or self.session != row["session_id"]
                    or self.rig_hash != row.get("rig_hash")
                    or slot[:-1] != [row["exposure_ns"], row["sample_ns"], row["frame"]]):
                stats["wrong_route"] += 1
                return  # A stale packet must not steal the pending slot.
            if reason is not None:
                stats["losses"][reason] += 1
                del pending[seq]
            else:
                stats["received"] += 1
                stats["out_of_order"] += int(next(iter(pending)) != seq)
                slot[-1] = dict(row)
            self._flush(pending, stats)

    def _flush(self, pending, stats):
        while pending:
            seq = next(iter(pending))
            row = pending[seq][-1]
            if row is None:
                break
            del pending[seq]
            if self.post(row):
                stats["posted"] += 1
            else:
                stats["losses"]["event_queue"] += 1

    def finish(self):
        """Keep late losses explicit while preserving valid frames after a gap."""
        with self.lock:
            for name, pending in self.pending.items():
                stats = self.stats[name]
                for seq, slot in list(pending.items()):
                    if slot[-1] is None:
                        stats["losses"]["missing_reply"] += 1
                        del pending[seq]
                self._flush(pending, stats)
                stats["losses"] = dict(stats["losses"])
            return self.stats
