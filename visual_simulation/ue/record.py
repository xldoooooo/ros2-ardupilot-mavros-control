"""Export a recorded multi-aisle SITL flight to UE's observer-only replay format.

Integrate every drive tick once. Between ticks the true exposure pose and joints
refer to the same sparse plant snapshot. Image requests stay out of the observer.
"""

import argparse
import hashlib
import json
import math
import warnings
from contextlib import ExitStack, closing, nullcontext
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from ..camera_rig import CameraRig, ExposureClock
from ..factory import checked_asset
from ..factory.rig import Motion, Rig
from ..geometry import boxes_at
from ..inspection_media.handoff import jpeg_receipt, navigation_allowed, navigation_ranges, transient_jpeg, video_packet
from ..inspection_media.originals import (
    add_source_options,
    check_record,
    source_proof,
    verify_original,
)
from ..inspection_media.volume_io import local_proof
from ..layout import layout_digests
from ..recording import FLIGHT_FIELDS, file_digest, sha256, write_json
from ..replay import exposure_time_matches, recorded_metrics, recording_inputs, same_exposure
from ..review_inputs import current, indexed, record_path, review_streams, shared_record
from .bridge import (
    MAX_HEADER,
    MAX_ORGANS,
    ORGAN,
    SITES,
    advance_replay_clock,
    bind_geometry,
    state_parts,
    valid_replay_source,
)
from .StrawberrySim.Source import storage_guard

# UE loads both files into memory. Offsets and TArray lengths are signed int32.
MAX_BIN = (1 << 31) - 1
DEFAULT_BIN = 1 << 30
MAX_FRAMES = 120_000  # Also bound header memory during long stationary intervals.
MAX_TEXT = 256 << 20  # UE decodes UTF-8 into a second, wider string array.
PHYSICS = ("rpm", "phase_rad", "plant_source_s", "motor_source", "max_bend_m")
# Keep no raw log messages, machine identifiers, directory prefixes or control traffic.
INDEX = ("session_id", "camera_id", "seq", "frame", "t", "source_s", "source_ns", "sample_delta_ns", "exposure_ns",
         "width", "height", "rectified", "T_world_camera", "status", "reason", "retention", "path",
         "jpeg_bytes", "sha256", "latency_s", "encoding", "h264_sha256", "h264_bytes", "keyframe",
         "gray_sha256", "gray_bytes")


def _json(row):
    return json.dumps(row, allow_nan=False, separators=(",", ":"))


def _plan_digest(value):
    return isinstance(value, str) and len(value) == 64


class Replay:
    """One verified source session. The file boundary never advances a physical clock."""

    def __init__(self, root, site):
        self.root = Path(root)
        raw = (self.root / "summary.json").read_bytes()
        self.summary = info = json.loads(raw)
        self.summary_sha256 = hashlib.sha256(raw).hexdigest()
        bind_geometry({}, info)
        ids = info.get("camera_ids")
        if (type(info["schema_version"]) is not int or info["schema_version"] != 1
                or not info["volumes"] or site not in SITES or site != info["scene"]
                or info["layout_hash"] != info["layout_digests"]["layout_hash"]
                or ("binding_hash" in info and info["binding_hash"] != info["layout_digests"]["binding_hash"])
                or not valid_replay_source(info)
                or ("plan_hash" in info and not _plan_digest(info["plan_hash"]))
                or ("run_id" in info and not all(info.get(k) for k in FLIGHT_FIELDS))
                or not info["session_id"] or not info["rig_hash"] or not info["layout_hash"]
                or not ids or len(ids) != len(set(ids)) or set(ids) != info["cameras"].keys()
                or any(type(info[k]) is not int for k in ("origin_source_ns", "state_count",
                                                          "drive_count", "joint_count", "layout_revision"))):
            raise ValueError("分卷回放的版本、场地、会话或装配清单不符")
        start, last_t = 0, -math.inf
        files = ["frames.jsonl"]
        for i, volume in enumerate(info["volumes"], 1):
            stem = "replay" if i == 1 else f"replay-{i:03}"
            length = volume["bin_bytes"]
            if (volume["stem"] != stem or type(volume["global_start"]) is not int or volume["global_start"] != start
                    or type(volume["frames"]) is not int or not 0 < volume["frames"] <= MAX_FRAMES
                    or not last_t < volume["start_t"] <= volume["end_t"] < math.inf
                    or type(length) is not int or not 0 <= length <= MAX_BIN or length % ORGAN.itemsize
                    or (self.root / f"{stem}.bin").stat().st_size != length):
                raise ValueError(f"分卷 {stem} 的起点、时间或字节数不连续")
            start += volume["frames"]
            last_t = volume["end_t"]
            files.extend([f"{stem}.jsonl", f"{stem}.bin"])
        if start != info["state_count"]:
            raise ValueError("分卷总帧数与清单不符")
        # Check each file once before a receiver can consume an unverified payload.
        for name in files:
            if sha256(self.root / name) != info["sha256"].get(name):
                raise ValueError(f"分卷回放 {name} 摘要不符")
        if "run_id" not in info and "warnings" not in info:
            warnings.warn("旧分卷回放缺少独立航次号，仅能按采集会话核对曝光", RuntimeWarning)

    def provenance(self):
        """Original whole-flight counts are distinct from a selected rerender's deliveries."""
        return {"summary_sha256": self.summary_sha256, "volumes": len(self.summary["volumes"]),
                **{k: self.summary[k] for k in (*FLIGHT_FIELDS, "layout_id", "layout_revision", "layout_hash",
                                                 "rig_hash", "hall_sha256", "geometry_sha256", "organ_hash", "warnings")
                   if k in self.summary},
                **{k: self.summary[k] for k in ("session_id", "state_count", "origin_source_ns", "cameras")}}

    def _states(self, start, stop, stride):
        """Read each header once. Seek only selected snapshots and reuse the current one."""
        info = self.summary
        identity = ("scene", "session_id", "layout_id", "layout_revision", "layout_hash", "rig_hash", "camera_ids")
        if "run_id" in info:
            identity += FLIGHT_FIELDS
        if "source" in info:
            identity += ("source",)
        legacy = "run_id" not in info
        declared_plan = info.get("plan_hash", object())
        plan = declared_plan
        clock = {"origin_source_ns": info["origin_source_ns"]}
        previous = last_payload = None
        joints = 0
        for volume in info["volumes"]:
            stem = volume["stem"]
            end, cached_offset = 0, None
            with ((self.root / f"{stem}.jsonl").open("rb") as lines,
                  (self.root / f"{stem}.bin").open("rb") as data):
                for local in range(volume["frames"]):
                    line = lines.readline(MAX_HEADER + 1)
                    if not line.endswith(b"\n"):
                        raise ValueError(f"分卷 {stem} 缺行或状态头过长 {local}")
                    row = json.loads(line)
                    frame = volume["global_start"] + local
                    if legacy:
                        # Old exports may bind a recovered plan only in the summary.
                        # A frame-only declaration must persist across all volumes.
                        if not frame and "plan_hash" not in info and "plan_hash" in row:
                            plan = row["plan_hash"]
                            if not _plan_digest(plan):
                                raise ValueError(f"分卷 {stem} 首帧 plan_hash 无效")
                        if row.get("plan_hash", declared_plan) != plan:
                            raise ValueError(f"分卷 {stem} 帧 {local} 的 plan_hash 不符")
                    if (any(row.get(k) != info[k] for k in identity) or row.get("run_id") != info.get("run_id")
                            or row["frame"] != local
                            or row.get("global_frame") != frame or {"sensor", "captures", "protocol_version"} & row.keys()
                            or any(type(row[k]) is not int for k in ("frame", "global_frame", "drive_index",
                                                                    "count", "offset_bytes"))):
                        raise ValueError(f"分卷 {stem} 帧 {local} 的身份或帧号不符")
                    source, joint = row.get("source_s"), row["gimbal_source_s"]
                    if (not advance_replay_clock(row, clock) or (local == 0 and row["t"] != volume["start_t"])
                            or (joint is not None and not joint <= source)
                            or (previous and joint != source and (joint != previous["gimbal_source_s"]
                                                                 or row["gimbals"] != previous["gimbals"]))):
                        raise ValueError(f"分卷 {stem} 帧 {local} 的源时刻不符或倒退")
                    joints += int(joint == source)
                    prior = previous["drive_index"] if previous else -1
                    same = previous is not None and row["drive_index"] == prior
                    if same:
                        if any(row[k] != previous[k] for k in (*PHYSICS, "count")):
                            raise ValueError(f"同一物理源的状态不符 {frame}")
                    elif row["drive_index"] != prior + 1 or row["plant_source_s"] != source:
                        raise ValueError(f"物理源时刻或驱动序号不连续 {frame}")
                    # An off-tick exposure shares an offset inside one volume. At a
                    # split the entire snapshot is written again at the new byte zero.
                    offset = previous["offset_bytes"] if same and local else end
                    end = offset + row["count"] * ORGAN.itemsize
                    if (row["offset_bytes"] != offset or not 0 <= row["count"] <= MAX_ORGANS
                            or end > volume["bin_bytes"]):
                        raise ValueError(f"分卷 {stem} 帧 {local} 的植株偏移或长度不符")
                    selected = start <= frame < stop and (frame - start) % stride == 0
                    boundary = (same and not local) or local == volume["frames"] - 1
                    if (selected or boundary) and cached_offset != (offset, end):
                        data.seek(offset)
                        payload = data.read(end - offset)
                        if len(payload) != end - offset:
                            raise ValueError(f"分卷 {stem} 植株数据不完整")
                        cached_offset = (offset, end)
                    if same and not local and last_payload != payload:
                        raise ValueError(f"分卷 {stem} 首个重复物理快照发生变化")
                    if local == volume["frames"] - 1:
                        last_payload = payload
                    row.update(volume=stem, observer_frame=local, frame=frame)
                    previous = row
                    yield row, payload if selected else None
                if lines.read(1) or end != volume["bin_bytes"] or previous["t"] != volume["end_t"]:
                    raise ValueError(f"分卷 {stem} 末尾、字节数或终点时刻不符")
        if previous["drive_index"] + 1 != info["drive_count"] or joints != info["joint_count"]:
            raise ValueError("分卷的物理驱动或关节样本总数不符")

    def states(self, *, start=0, count=None, stride=1, geometry=None):
        """Join the sorted exposure log on global state, even across a shared drive tick."""
        geometry = {} if geometry is None else geometry
        bind_geometry(geometry, self.summary)
        total = self.summary["state_count"]
        stop = total if count is None else start + (count - 1) * stride + 1
        if start < 0 or stride < 1 or not start < stop <= total:
            raise ValueError("回放范围超出分卷状态总数")
        cameras = self.summary["cameras"]
        stats = {key: {"ok": 0, "dropped": 0} for key in cameras}
        last_seq = dict.fromkeys(cameras, -1)
        fields = ("volume", "observer_frame", "global_frame", "source_ns", "source_s", "plant_source_s", "t")
        prior_ns = -1
        with (self.root / "frames.jsonl").open("rb") as lines:
            events = map(json.loads, lines)
            event = next(events, None)
            for row, payload in self._states(start, stop, stride):
                bind_geometry(geometry, row)
                group = {}
                while event is not None and event["global_frame"] <= row["frame"]:
                    bind_geometry(geometry, event)
                    name = event["camera_id"]
                    if (name not in cameras or any(event[k] != row[k] for k in fields)
                            or any(type(event[k]) is not int for k in ("frame", "observer_frame", "global_frame",
                                                                      "source_ns", "seq", "exposure_ns",
                                                                      "sample_delta_ns"))
                            or event["frame"] != row["source_frame"]
                            or event.get("session_id", None if "run_id" in row else row["session_id"]) != row["session_id"]
                            or event.get("rig_hash", row["rig_hash"]) != row["rig_hash"]
                            or event["seq"] <= last_seq[name] or event["exposure_ns"] <= prior_ns
                            or not exposure_time_matches(event, self.summary["origin_source_ns"])
                            or event["status"] not in ("ok", "drop")):
                        raise ValueError(f"分卷曝光索引、会话或序号错误 {name} 帧 {row['frame']}")
                    last_seq[name] = event["seq"]
                    if event["status"] == "ok":
                        if name in group or row["gimbal_source_s"] != row["source_s"]:
                            raise ValueError(f"同一状态重复曝光或缺少实录关节 {name} 帧 {row['frame']}")
                        group[name] = event
                        stats[name]["ok"] += 1
                    else:
                        stats[name]["dropped"] += 1
                    event = next(events, None)
                prior_ns = row["source_ns"]
                if payload is not None:
                    yield row, payload, group
        if event is not None or any(stats[k][f] != cameras[k][f] for k in cameras for f in ("ok", "dropped")):
            raise ValueError("分卷曝光索引有未匹配项或总数不符")


def _sort_exposures(record):
    """Use the shared rows when present. A standalone export keeps only offsets in RAM."""
    path = record / "exposures.jsonl"
    cached = indexed(path)
    order, identities = {}, set()
    with path.open("rb") as lines:
        if cached is None:
            def read():
                offset = 0
                for line in lines:
                    if not line.endswith(b"\n"):
                        raise ValueError("曝光日志截断")
                    yield offset, json.loads(line)
                    offset += len(line)
            source = read()
        else:
            source = enumerate(row for _, row in cached)
        for offset, row in source:
            if not all(type(row[k]) is int for k in ("frame", "exposure_ns", "seq")):
                raise ValueError("曝光帧号或时间类型错误")
            camera, seq = row["camera_id"], row["seq"]
            key = row["frame"], row["exposure_ns"], camera
            if key in order or (camera, seq) in identities:
                raise ValueError(f"曝光重复 {camera} {seq}")
            identities.add((camera, seq))
            order[key] = offset
        for key in sorted(order):
            if cached is not None:
                yield cached[order[key]][1]
            else:
                lines.seek(order[key])
                yield json.loads(lines.readline())


def _source(truths, drives, joints, events, origin):
    """Join the asynchronous rig log back to its FDM sample, including off-tick exposures."""
    drive, joint, event = next(drives, None), next(joints, None), next(events, None)
    last = None
    for truth in truths:
        frame, t = truth["seq"], truth["t"]
        if last and (frame <= last["seq"] or t <= last["t"] or truth["source_s"] <= last["source_s"]):
            raise ValueError(f"源时间重复或倒退 {frame}")
        tick = sample = None
        if drive and drive["t"] <= t:
            if any(truth[k] != drive[k] for k in ("t", "source_s", "pose")) or not drive.get("valid", True):
                raise ValueError(f"drive 无效或与真值不符 {frame}")
            tick, drive = drive, next(drives, None)
        if joint and joint["frame"] <= frame:
            if (joint["frame"] != frame or joint["t"] != t
                    or joint.get("source_s", truth["source_s"]) != truth["source_s"]):
                raise ValueError(f"云台源帧或时间不符 {frame}")
            sample, joint = joint, next(joints, None)
        captures = []
        while event and event["frame"] <= frame:
            if (event["frame"] != frame or event["t"] != t or event["source_s"] != truth["source_s"]
                    or ("stamp_ns" in truth and event.get("sample_ns") != truth["stamp_ns"])):
                raise ValueError(f"曝光源帧或时间不符 {frame}")
            if last and event["exposure_ns"] <= round(last["source_s"] * 1e9) - origin:
                raise ValueError(f"未使用首次到达曝光时刻的源帧 {frame}")
            captures.append(event)
            event = next(events, None)
        if tick or sample or captures:
            yield truth, tick, sample, captures
        last = truth
    if drive or joint or event:
        raise ValueError("记录末尾有找不到真值的驱动、云台或曝光")


class _Volumes:
    """UE uses zero-based local frame numbers. The index also carries global and FDM IDs."""

    def __init__(self, directory, stack, limit):
        self.directory, self.stack, self.limit = directory, stack, limit
        self.volumes = []
        self.total = 0
        self.previous = None

    def append(self, header, payload):
        if header["count"] > MAX_ORGANS or len(payload) > self.limit:
            raise ValueError("单帧植株状态超过 UE 或分卷上限")
        if (not self.volumes or self.volumes[-1]["frames"] >= MAX_FRAMES
                or self.lines.tell() + MAX_HEADER > MAX_TEXT
                or (header["drive_index"] != self.previous and self.data.tell() + len(payload) > self.limit)):
            self.stack.close()
            stem = "replay" if not self.volumes else f"replay-{len(self.volumes)+1:03}"
            self.data = self.stack.enter_context((self.directory / f"{stem}.bin").open("xb"))
            self.lines = self.stack.enter_context((self.directory / f"{stem}.jsonl").open("xb"))
            self.volumes.append({"stem": stem, "frames": 0, "global_start": self.total, "start_t": header["t"]})
            self.previous = None
        volume = self.volumes[-1]
        if header["drive_index"] != self.previous:
            self.offset = self.data.tell()
            self.data.write(payload)
            self.previous = header["drive_index"]
        local = volume["frames"]
        line = _json(dict(header, frame=local, global_frame=self.total, offset_bytes=self.offset)).encode()
        if len(line) > MAX_HEADER:
            raise ValueError("单帧状态头超过 UE 上限")
        self.lines.write(line + b"\n")
        volume.update(frames=local + 1, end_t=header["t"], bin_bytes=self.data.tell())
        self.total += 1
        return {"volume": volume["stem"], "observer_frame": local, "global_frame": self.total - 1}


def _validate(event, spec, clock, header, poses, record, stats, originals, retention, photos=None, ranges=None):
    """Check true sample time, optical transform, physics, and the original JPEG if retained."""
    name, seq = event["camera_id"], event["seq"]
    if (seq < 0 or clock.time_ns(name, seq) != event["exposure_ns"]
            or not exposure_time_matches(event, None) or event["source_ns"] != header["source_ns"]
            or event["session_id"] != header["session_id"] or event["rig_hash"] != header["rig_hash"]
            or any(event[k] != spec[k] for k in ("width", "height"))
            or event["rectified"] != (spec["output_mode"] == "rectified")):
        raise ValueError(f"曝光时钟、来源或相机配置不符 {name} {seq}")
    if event["status"] == "drop":
        stats["dropped"] += 1
        return
    if event["status"] != "ok" or name not in poses or event["T_world_camera"] != poses[name].tolist():
        raise ValueError(f"曝光状态、云台或光心姿态不符 {name} {seq}")
    for field in PHYSICS:
        if event[field] != header[field]:
            raise ValueError(f"复算 {field} 与原始记录不同 {name} {seq}，请核对动力学版本")
    folder = "frames" if spec["role"] == "navigation" else "rig_frames/" + name
    path = f"{folder}/{seq+1:07d}.jpeg"
    mode = event.get("retention", "full")
    if mode == "navigation":
        if (retention != "checkpoints" or spec["role"] != "navigation" or event["path"] != path
                or not navigation_allowed(event, ranges) or photos is None or (name, seq) in photos):
            raise ValueError(f"下视灰度摘要、录像区间或留存策略不符 {name} {seq}")
        stats["navigation_only"] = stats.get("navigation_only", 0) + 1
        stats["ok"] += 1
        return
    packet = video_packet(event, photos is not None and mode != "full")
    if packet is None or (packet and spec["outputs"]["codec"] != "h264"):
        raise ValueError(f"录像编码或 H.264 回执不符 {name} {seq}")
    if event["path"] != path or (not packet and not event["sha256"]):
        raise ValueError(f"原片路径或摘要不符 {name} {seq}")
    image = photos.pop((name, seq), None) if photos is not None else None
    if image is not None and not (bool(packet) == spec["outputs"]["record"] and jpeg_receipt(image)
                                  and image["jpeg_bytes"] == event["jpeg_bytes"]
                                  and video_packet(image, bool(packet)) == packet and same_exposure(image, event)):
        raise ValueError(f"定点抓拍与曝光或录像回执不符 {name} {seq}")
    if mode != "full":
        # Old events exports predate the manifest field. Never infer checkpoints.
        policy = "events" if retention is None else retention
        if mode != policy or not transient_jpeg(mode, spec) or not (packet or jpeg_receipt(event)):
            raise ValueError(f"原片保留策略、字节数或摘要不符 {name} {seq}")
        # Spare JPEGs may exist in memory only. A selected photo must have a local original.
        if image is not None:
            verify_original(record, event)
        stats["events_only"] += 1
    else:
        if verify_original(record, event, originals) is not None:
            stats["verified_from_archive"] = stats.get("verified_from_archive", 0) + 1
        stats["verified_originals"] += 1
    stats["ok"] += 1


def _replay(record, source, rig, motion, world, metadata, origin, volumes, index, originals, retention,
            photos=None, ranges=None):
    """Recompute drive dynamics once and compare the actual exposures against that state."""
    specs = rig.cameras
    external = set(rig.snapshot.get("scene_parents", []))
    boxes = [box for box in world.get("boxes", []) if box["id"] in external]
    clock = ExposureClock(specs)
    stats = {name: {"ok": 0, "dropped": 0, "verified_originals": 0, "events_only": 0} for name in specs}
    drives = samples = 0
    peak = 0.
    gimbals, joint_source = {}, None
    for truth, tick, sample, captures in source:
        t, source_s = truth["t"], truth["source_s"]
        poses, parents = {}, {}
        for box in boxes_at(boxes, t):
            matrix = np.eye(4)
            matrix[:3, 3] = box["center"]
            parents[box["id"]] = matrix
        if tick:
            motion.advance(tick)
            state, payload = state_parts(drives, tick, motion)
            drives += 1
            peak = max(peak, state["max_bend_m"])
            driven = rig.poses(tick["pose"], source_s, tick.get("commands"), parents, allow_missing=True)
        if not drives:
            raise ValueError("曝光之前没有物理驱动")
        if sample:
            # A joint sample on this drive tick already has its checked pose.
            poses = driven if tick else rig.exposed_poses(truth["pose"], source_s, [], parents, allow_missing=True)
            if rig.gimbals != sample["gimbals"]:
                raise ValueError(f"复算云台与实录不同 {truth['seq']}")
            # Match Qt's last-known joint telemetry, without looking into the future.
            gimbals, joint_source = sample["gimbals"], source_s
            samples += 1
        header = dict(state, **metadata, t=t, source_s=source_s, source_ns=round(source_s * 1e9) - origin,
                      source_frame=truth["seq"], drive_index=drives - 1, pose=truth["pose"],
                      gimbals=gimbals, gimbal_source_s=joint_source)
        position = volumes.append(header, payload)
        for event in captures:
            name = event["camera_id"]
            if name not in specs:
                raise ValueError(f"不在本航次的相机 {name}")
            _validate(event, specs[name], clock, header, poses, record, stats[name], originals,
                      retention, photos, ranges)
            row = {k: event[k] for k in INDEX if k in event}
            if event["status"] != "ok" or event.get("retention", "full") != "full":
                row.pop("path", None)
            row.update(**position, plant_source_s=header["plant_source_s"])
            index.write(_json(row) + "\n")
    if not drives or not samples:
        raise ValueError("缺少 drive 或 rig 实录")
    if photos:
        raise ValueError("定点抓拍缺少对应曝光")
    return {"drive_count": drives, "joint_count": samples, "state_count": volumes.total, "max_bend_m": peak,
            "volumes": volumes.volumes, "cameras": stats}


def _transitions(record, manifest, notices):
    """Join one-based plan endpoints to measured zero-based waypoint arrivals."""
    times = {}
    try:
        metrics = recorded_metrics(record, manifest)
        times = {row["waypoint"] + 1: row["t"] for row in metrics.get("waypoints", [])}
    except (OSError, ValueError, TypeError, KeyError) as exc:
        notices.append(f"未采用换廊时刻 · {exc}")
    scene = manifest["scene"]
    return [dict(crossing, start_t=times.get(crossing["start_index"]), end_t=times.get(crossing["end_index"]))
            for crossing in scene["inspection_plan"]["transitions"]]


def export(record, output, *, max_bin_bytes=DEFAULT_BIN, originals=None):
    """Verify the full recording before publishing. Missing originals require an in-memory
    VerifiedOriginals from inspection_media.originals.verify_volumes for this recording.
    """
    record, output = Path(record), Path(output)
    check_record(record, originals)
    if output.exists() or not ORGAN.itemsize <= max_bin_bytes <= MAX_BIN:
        raise ValueError("请使用新目录，分卷上限为 20 至 2147483647 字节")
    manifest = json.loads((record / "manifest.json").read_text())
    if manifest["status"] == "running" or manifest["mode"] != "sitl":
        raise ValueError("需要已结束的 SITL 航次")
    originals = local_proof(record, manifest, originals)
    identity, snapshot = recording_inputs(record, manifest)
    scene = manifest["scene"]
    world = scene["world"]
    site, layout = world["crop"]["site"], world["layout"]
    if (site not in SITES or "layout_hash" not in identity or not snapshot
            or not identity.get("session_id") or "origin_source_ns" not in identity):
        raise ValueError("观察回放需要完整的场地、器官绑定和采集会话")
    cfg = manifest["experiment"]
    rig = CameraRig(snapshot, cfg.get("sensors", "all"))
    retention = cfg.get("rig_retention")
    if retention == "checkpoints" and cfg.get("inspection") is not True:
        raise ValueError("checkpoints 需要开启巡检录像")
    summaries = manifest.get("inspections") or [manifest.get("inspection") or {}]
    ranges = navigation_ranges(cfg, summaries, rig.cameras)
    photos = None
    if ranges is not None:
        from ..inspection_media.volume_report import _photos

        photos, _ = _photos(record, manifest)
    asset = checked_asset(world, "hall")
    digest = sha256(asset)
    if digest != manifest["assets"][str(asset)]:
        raise ValueError("场地 GLB 版本与实录不符")
    motion = Motion(world, Rig(asset, world["origin"]))
    meta = {"scene": site, "session_id": identity["session_id"], "source": "replay", "paused": False,
            "playback_speed": 1, "layout_id": layout["layout_id"], "layout_revision": layout["revision"],
            "layout_hash": identity["layout_hash"], "rig_hash": rig.rig_hash, "camera_ids": list(rig.cameras)}
    if identity.get("run_id"):
        meta.update({key: identity[key] for key in FLIGHT_FIELDS})
    elif "plan_hash" in identity:
        meta["plan_hash"] = identity["plan_hash"]
    capture = manifest["rig_capture"]
    origin = capture["origin_source_ns"]
    # Sparse states, header and indices. Rounds can have very different vegetation motion.
    exposures = sum(c["expected"] for c in capture["cameras"].values())
    with ExitStack() as budget:
        budget.enter_context(storage_guard.reserve([(output, exposures * 65536 + 64 * 2**20)]))
        output.parent.mkdir(exist_ok=True, parents=True)
        tmp = budget.enter_context(TemporaryDirectory(dir=output.parent))
        directory = Path(tmp) / "data"
        directory.mkdir()
        with (closing(_sort_exposures(record)) as events,
              closing(review_streams(record, "truth")) as truths,
              closing(review_streams(record, "drive")) as drives,
              closing(review_streams(record, "rig")) as joints,
              ExitStack() as stack,
              (directory / "frames.jsonl").open("x", encoding="utf-8") as index):
            volumes = _Volumes(directory, stack, max_bin_bytes)
            source = _source(truths, drives, joints, events, origin)
            report = _replay(record, source, rig, motion, world, meta, origin, volumes, index, originals,
                             retention, photos, ranges)
        if photos is not None:
            report["rig_video"] = "nvenc"
        if retention is not None:
            report["rig_retention"] = retention
        for name, stats in report["cameras"].items():
            measured = capture["cameras"][name]
            if stats["ok"] + stats["dropped"] != measured["expected"] or stats["ok"] != measured["delivered"]:
                raise ValueError(f"原始曝光记录不完整 {name}")
            stats["unsubscribed"] = measured["unsubscribed"]
        files = {p.name: file_digest(p) for p in sorted(directory.iterdir())}
        code = {k: manifest["code"].get(k) for k in ("git", "python_sha256", "graphics_sha256")}
        transitions = _transitions(record, manifest, identity["warnings"])
        report.update(identity)
        report.update(meta, schema_version=1, flight_status=manifest.get("flight_status", manifest["status"]),
                      origin_source_ns=origin, recording_code=code, layout_digests=layout_digests(layout),
                      hall_sha256=digest, transitions=transitions, sha256=files)
        write_json(directory / "summary.json", report)
        if data := current(record):
            data.validate()
        directory.rename(output)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("record", type=Path, help="已结束的多廊 SITL 航次目录")
    parser.add_argument("--output", type=Path, required=True, help="新的观察回放目录")
    parser.add_argument("--max-bin-bytes", type=int, default=DEFAULT_BIN, help="每卷稀疏表字节上限")
    add_source_options(parser)
    args = parser.parse_args()
    try:
        args.record = record_path(args.record)
        with shared_record(args.record, metrics=False) if args.original_report else nullcontext():
            originals = source_proof(args.record, args)
            report = export(args.record, args.output, max_bin_bytes=args.max_bin_bytes, originals=originals)
    except (OSError, TypeError, KeyError, RuntimeError, ValueError) as exc:
        parser.error(f"航次导出失败 {exc}")
    print(json.dumps(report, ensure_ascii=False))


if __name__ == "__main__":
    main()
