"""Correlate one onboard business event with all required exposures of a frozen rig."""

import json
import os
import time
from concurrent.futures import ThreadPoolExecutor

from ..recording import write_json
from .gimbal import PlateReader
from .handoff import archive_capacity, check_sync
from .rig_video import Track, original
from .storage import RejectedTransfer


def capture_time(row):
    """A fitted SITL sample clock can lead the actual receipt of its source tick."""
    return min(row["sample_ns"], row.get("fdm_arrival_ns", row.get("queued_ns", row["sample_ns"])))


class RigStorage:
    """Keep legacy 09/08 messages single-valued and retain a separate per-camera ledger."""

    def __init__(self, root, record, scene, cameras, rig_hash):
        self.root, self.record, self.cameras = root, record, cameras
        self.group_limit = max(archive_capacity(c) for c in cameras.values())
        self.rig_hash = rig_hash
        self.plan_hash = scene.get("inspection_plan", {}).get("plan_hash")
        self.targets = {p["index"]: p.get("target_ids", {}) for p in scene["waypoints"]}
        self.reader = PlateReader(scene["world"]["targets"])
        self.snapshot = {name for name, c in cameras.items() if c["outputs"]["snapshot"]}
        primary = sorted(n for n in self.snapshot if cameras[n]["role"] == "inspection"
                         and cameras[n]["required"] and cameras[n]["outputs"]["record"])
        if not primary:
            raise ValueError("巡检至少需要一路启用录像与抓拍的必需巡检相机")
        self.primary = primary[0]  # Stable across instance reorderings.
        self.paired = check_sync(cameras)
        for index, targets in self.targets.items():
            if set(targets) - (self.paired & self.snapshot):
                raise ValueError(f"航点 {index} 要求的巡检相机未配置 {sorted(targets)}")
        self.tracks, self.errors = {}, {}
        session = "rig-" + str(time.time_ns())
        try:
            for name, camera in cameras.items():
                if not camera["outputs"]["record"] and name not in self.snapshot:
                    if name in self.paired:
                        raise ValueError(f"必需相机 {name} 未开启巡检留档")
                    continue
                try:
                    self.tracks[name] = Track(root, record, session, camera)
                except Exception as exc:
                    if camera["required"]:
                        raise
                    self._optional(name, exc)
            self.events = (root / "events.jsonl").open("x", buffering=1)
        except BaseException:
            self.close()
            raise
        archive = self.tracks[self.primary].archive
        self.photos, self.inventory = archive.photos, archive.inventory
        self.pts, self.timings = archive.pts, archive.timings
        self.pending = {}
        self.photos_by_camera = {n: 0 for n in self.snapshot}
        self.per_camera = {}
        self.sync = []

    def _optional(self, name, error):
        if self.errors.get(name) == str(error):
            return
        self.errors[name] = str(error)
        print(f"警告 · 选配相机 {name} 的媒体不可用 · {error}", flush=True)

    def frame(self, row, request):
        """Keep independent video clocks. A capture needs one common source instant."""
        name, exposure = row["camera_id"], row["exposure_ns"]
        if name not in self.tracks:
            return None
        try:
            self.tracks[name].submit(row)
        except ValueError as exc:
            if self.cameras[name]["required"]:
                raise
            self._optional(name, exc)
            return None
        if (not request or capture_time(row) < request["arrival_ns"]
                or name not in self.paired | self.snapshot):
            return None
        if row.get("encoding") == "h264":
            # Video-only exposures cannot satisfy a still request. Keep the original
            # JPEG and both digests, but never retain or serialize the movie payload.
            if not row.get("_jpeg"):
                return None
            row = dict(row)
            row.pop("_h264", None)
        group = self.pending.setdefault(exposure, {})
        group[name] = row
        if len(self.pending) > self.group_limit:
            del self.pending[min(self.pending)]
        if not self.paired.issubset(group):
            return None
        # A slow archive can deliver one lane several requests late. Preserve
        # partial groups for newer requests that faster cameras already posted.
        self.pending = {ns: partial for ns, partial in self.pending.items() if ns > exposure}
        if any(capture_time(group[n]) < request["arrival_ns"] for n in self.paired):
            return None
        return group

    def photo(self, metadata, group, *, defer=False, corrupt=False):
        """Verify every required original before exposing one event to the projector."""
        event_id = f"{metadata['command_id']}:{metadata['sequence']}"
        reference = group[self.primary]
        instant = reference["exposure_ns"]
        event = dict(metadata, event_id=event_id, rig_hash=self.rig_hash, plan_hash=self.plan_hash,
                     exposure_ns=instant, target_ids=self.targets.get(metadata["waypoint_index"], {}), images={})
        # Publish the primary last, after the associated originals are accounted for.
        result = None
        for name in sorted(group, key=lambda key: key == self.primary):
            track = self.tracks[name]
            row = dict(group[name])
            try:
                if (capture_time(row) < metadata["arrival_ns"] or row["rig_hash"] != self.rig_hash
                        or any(row[key] != reference[key] for key in
                        ("exposure_ns", "session_id", "sample_ns", "frame"))):
                    raise ValueError(f"{name} 非同刻曝光或装配不符")
                data = original(self.record, row, capture=True)
            except (ValueError, OSError) as exc:
                if name in self.paired:
                    raise
                self._optional(name, exc)
                continue
            row["original_path"] = os.path.relpath(self.record / row["path"], self.root)
            if name in self.snapshot:
                primary = name == self.primary
                identity = {key: row[key] for key in ("frame", "seq", "t", "exposure_ns")}
                meta = dict(metadata, camera_id=name, rig_hash=self.rig_hash, plan_hash=self.plan_hash,
                            event_id=event_id, exposure=identity)
                try:
                    item = track.archive.photo(meta, data, defer=primary and defer, corrupt=primary and corrupt)
                    if item["sha256"] != row["sha256"]:
                        raise ValueError(f"{name} 入库原片摘要不符")
                except Exception as exc:
                    if name in self.paired:
                        raise
                    self._optional(name, exc)
                    continue
                self.photos_by_camera[name] += 1
                row.update(original_path=track.relative(item["original_path"]), media_id=item["id"])
                if "visible" not in row:
                    # A missed print is a separate coverage result. It never
                    # changes the exposure chosen for this business event.
                    row.update(visible=self.reader.detect(data), visible_method="image_template")
                if primary:
                    result = item
            event["images"][name] = row
        times = [image["sample_ns"] for image in event["images"].values()]
        self.sync.append(max(times) - min(times))
        self.events.write(json.dumps(event, separators=(",", ":"), allow_nan=False) + "\n")
        return result

    def process_photo(self, key):
        track = self.tracks[self.primary]
        result = track.archive.process_photo(key)
        write_json(track.root / "inventory.json", track.archive.inventory)
        return result

    def finalize(self, metadata, counts, *, corrupt=False):
        """Await independent decoders after landing and block 08 on any required failure."""
        errors, rejected = [], None
        meta = dict(metadata, rig_hash=self.rig_hash, plan_hash=self.plan_hash)
        # The finish event follows the last frame. Release native encoders one at
        # a time on their own threads before starting parallel video verification.
        for track in self.tracks.values():
            track.stop()
        with ThreadPoolExecutor(max_workers=len(self.tracks)) as pool:
            jobs = {name: pool.submit(track.finish, meta, counts[name], lanes=len(self.tracks),
                                      corrupt=corrupt and name == self.primary)
                    for name, track in self.tracks.items()}
            for name, job in jobs.items():
                track = self.tracks[name]
                error = None
                try:
                    job.result()
                except RejectedTransfer as exc:
                    rejected = exc
                except Exception as exc:  # noqa: BLE001 - report every independent track after landing.
                    error = str(exc) or type(exc).__name__
                try:
                    write_json(track.root / "inventory.json", track.archive.inventory)
                except OSError as exc:
                    error = error or f"媒体清单写入失败 {exc}"
                if error:
                    track.stats["error"] = error
                    if self.cameras[name]["required"]:
                        errors.append(f"{name} {error}")
                    else:
                        self._optional(name, error)
                self.per_camera[name] = track.stats
        for name in self.errors.keys() - self.per_camera.keys():
            self.per_camera[name] = dict(counts[name], error=self.errors[name], written=0, decoded=0,
                                         missing=counts[name]["expected"])
        self.timings["packet_high_water"] = max(track.stats["queue_peak"] for track in self.tracks.values())
        self.timings["video_ready_ns"] = time.time_ns()
        if errors:
            raise ValueError("，".join(errors))
        if rejected:
            raise rejected

    def summary(self):
        return {"rig_hash": self.rig_hash, "plan_hash": self.plan_hash, "primary_camera": self.primary,
                "per_camera": self.per_camera, "photos_by_camera": self.photos_by_camera,
                "max_capture_skew_ns": max(self.sync, default=None), "optional_errors": self.errors,
                "dropped": sum(s["missing"] for s in self.per_camera.values())}

    def close(self):
        for track in self.tracks.values():
            track.close()
        if hasattr(self, "events"):
            self.events.close()
