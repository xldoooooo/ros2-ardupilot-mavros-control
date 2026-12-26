"""Export a recorded multi-aisle SITL flight to UE's observer-only replay format.

Integrate every drive tick once. Between ticks the true exposure pose and joints
refer to the same sparse plant snapshot. Image requests stay out of the observer.
"""

import argparse
import json
import sqlite3
from contextlib import ExitStack, closing
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from ..camera_rig import CameraRig, ExposureClock
from ..factory import checked_asset
from ..factory.rig import Motion, Rig
from ..geometry import boxes_at
from ..layout import layout_digests
from ..recording import iter_streams, sha256, write_json
from .bridge import MAX_HEADER, MAX_ORGANS, ORGAN, SITES, state_parts

# UE loads both files into memory. Offsets and TArray lengths are signed int32.
MAX_BIN = (1 << 31) - 1
DEFAULT_BIN = 1 << 30
MAX_FRAMES = 120_000  # Also bound header memory during long stationary intervals.
MAX_TEXT = 256 << 20  # UE decodes UTF-8 into a second, wider string array.
PHYSICS = ("rpm", "phase_rad", "plant_source_s", "motor_source", "max_bend_m")
# Keep no raw log messages, machine identifiers, directory prefixes or control traffic.
INDEX = ("camera_id", "seq", "frame", "t", "source_s", "source_ns", "sample_delta_ns", "exposure_ns",
         "width", "height", "rectified", "T_world_camera", "status", "reason", "retention", "path",
         "jpeg_bytes", "sha256", "latency_s")


def _json(row):
    return json.dumps(row, allow_nan=False, separators=(",", ":"))


def _sort_exposures(db, record):
    """Sort only offsets, keeping the full asynchronously written image log on disk once."""
    db.execute("CREATE TABLE exposures(frame INTEGER, ns INTEGER, camera TEXT, seq INTEGER, offset INTEGER,"
               " PRIMARY KEY(frame,ns,camera), UNIQUE(camera,seq)) WITHOUT ROWID")
    with (record / "exposures.jsonl").open("rb") as lines:
        offset = 0
        with db:
            for line in lines:
                row = json.loads(line)
                if not line.endswith(b"\n") or not all(type(row[k]) is int for k in ("frame", "exposure_ns", "seq")):
                    raise ValueError("曝光日志截断或帧号、时间类型错误")
                try:
                    db.execute("INSERT INTO exposures VALUES (?,?,?,?,?)",
                               (row["frame"], row["exposure_ns"], row["camera_id"], row["seq"], offset))
                except sqlite3.IntegrityError as exc:
                    raise ValueError(f"曝光重复 {row['camera_id']} {row['seq']}") from exc
                offset += len(line)
        for offset, in db.execute("SELECT offset FROM exposures ORDER BY frame,ns,camera"):
            lines.seek(offset)
            yield json.loads(lines.readline())


def _source(record, events, origin):
    """Join the asynchronous rig log back to its FDM sample, including off-tick exposures."""
    drives, joints = iter_streams(record, "drive"), iter_streams(record, "rig")
    drive, joint, event = next(drives, None), next(joints, None), next(events, None)
    last = None
    for truth in iter_streams(record, "truth"):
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
            if event["frame"] != frame or event["t"] != t or event["source_s"] != truth["source_s"]:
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


def _validate(event, spec, clock, header, poses, record, stats):
    """Check true sample time, optical transform, physics, and the original JPEG if retained."""
    name, seq = event["camera_id"], event["seq"]
    if (seq < 0 or clock.time_ns(name, seq) != event["exposure_ns"]
            or event["sample_delta_ns"] != header["source_ns"] - event["exposure_ns"]
            or event["sample_delta_ns"] < 0 or event["source_ns"] != header["source_ns"]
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
    if event["path"] != path or not event["sha256"]:
        raise ValueError(f"原片路径或摘要不符 {name} {seq}")
    if event.get("retention") == "events":
        stats["events_only"] += 1
    else:
        file = record / path
        if file.stat().st_size != event["jpeg_bytes"] or sha256(file) != event["sha256"]:
            raise ValueError(f"原片长度或摘要不符 {name} {seq}")
        stats["verified_originals"] += 1
    stats["ok"] += 1


def _replay(record, events, rig, motion, world, metadata, origin, volumes, index):
    """Recompute drive dynamics once and compare the actual exposures against that state."""
    specs = rig.cameras
    external = set(rig.snapshot.get("scene_parents", []))
    boxes = [box for box in world.get("boxes", []) if box["id"] in external]
    clock = ExposureClock(specs)
    stats = {name: {"ok": 0, "dropped": 0, "verified_originals": 0, "events_only": 0} for name in specs}
    drives = samples = 0
    peak = 0.
    gimbals, joint_source = {}, None
    for truth, tick, sample, captures in _source(record, events, origin):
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
            rig.poses(tick["pose"], source_s, tick.get("commands"), parents, allow_missing=True)
        if not drives:
            raise ValueError("曝光之前没有物理驱动")
        if sample:
            poses = rig.exposed_poses(truth["pose"], source_s, [], parents, allow_missing=True)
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
            _validate(event, specs[name], clock, header, poses, record, stats[name])
            row = {k: event[k] for k in INDEX if k in event}
            if event["status"] != "ok" or event.get("retention") == "events":
                row.pop("path", None)
            row.update(**position, plant_source_s=header["plant_source_s"])
            index.write(_json(row) + "\n")
    if not drives or not samples:
        raise ValueError("缺少 drive 或 rig 实录")
    return {"drive_count": drives, "joint_count": samples, "state_count": volumes.total, "max_bend_m": peak,
            "volumes": volumes.volumes, "cameras": stats}


def _transitions(record, scene):
    """Join one-based plan endpoints to measured zero-based waypoint arrivals."""
    metrics = record / "metrics.json"
    times = {}
    if metrics.is_file():
        for row in json.loads(metrics.read_text()).get("waypoints", []):
            times[row["waypoint"] + 1] = row["t"]
    return [dict(crossing, start_t=times.get(crossing["start_index"]), end_t=times.get(crossing["end_index"]))
            for crossing in scene["inspection_plan"]["transitions"]]


def export(record, output, *, max_bin_bytes=DEFAULT_BIN):
    """Publish an observer replay only after verifying the entire recording and its sources."""
    record, output = Path(record), Path(output)
    if output.exists() or not ORGAN.itemsize <= max_bin_bytes <= MAX_BIN:
        raise ValueError("请使用新目录，分卷上限为 20 至 2147483647 字节")
    manifest = json.loads((record / "manifest.json").read_text())
    if manifest["status"] == "running" or manifest["mode"] != "sitl":
        raise ValueError("需要已结束的 SITL 航次")
    scene = manifest["scene"]
    world = scene["world"]
    site, layout = world["crop"]["site"], world["layout"]
    digests = layout_digests(layout)
    if (site not in SITES or site != layout["farm"] or scene["layout_hash"] != digests["layout_hash"]
            or world["crop"]["binding_hash"] != digests["binding_hash"]):
        raise ValueError("场地版本或器官绑定不符")
    rig = CameraRig(record / "camera_rig.json", manifest["experiment"]["sensors"])
    pipeline = manifest["rig_pipeline"]
    if rig.rig_hash != manifest["rig_hash"] or set(rig.cameras) != set(pipeline["cameras"]):
        raise ValueError("航次装配或相机列表不符")
    asset = checked_asset(world, "hall")
    digest = sha256(asset)
    if digest != manifest["assets"][str(asset)]:
        raise ValueError("场地 GLB 版本与实录不符")
    motion = Motion(world, Rig(asset, world["origin"]))
    meta = {"scene": site, "session_id": pipeline["session_id"], "source": "replay", "paused": False,
            "playback_speed": 1, "layout_id": layout["layout_id"], "layout_revision": layout["revision"],
            "layout_hash": digests["layout_hash"], "rig_hash": rig.rig_hash, "camera_ids": list(rig.cameras)}
    capture = manifest["rig_capture"]
    origin = capture["origin_source_ns"]
    output.parent.mkdir(exist_ok=True, parents=True)
    with TemporaryDirectory(dir=output.parent) as tmp:
        directory = Path(tmp) / "data"
        directory.mkdir()
        with (closing(sqlite3.connect(Path(tmp) / "index.db")) as db, ExitStack() as stack,
              (directory / "frames.jsonl").open("x", encoding="utf-8") as index):
            volumes = _Volumes(directory, stack, max_bin_bytes)
            report = _replay(record, _sort_exposures(db, record), rig, motion, world, meta, origin, volumes, index)
        for name, stats in report["cameras"].items():
            measured = capture["cameras"][name]
            if stats["ok"] + stats["dropped"] != measured["expected"] or stats["ok"] != measured["delivered"]:
                raise ValueError(f"原始曝光记录不完整 {name}")
            stats["unsubscribed"] = measured["unsubscribed"]
        files = {p.name: sha256(p) for p in sorted(directory.iterdir())}
        code = {k: manifest["code"].get(k) for k in ("git", "python_sha256", "graphics_sha256")}
        report.update(meta, schema_version=1, flight_status=manifest.get("flight_status", manifest["status"]),
                      origin_source_ns=origin, recording_code=code, layout_digests=digests, hall_sha256=digest,
                      transitions=_transitions(record, scene), sha256=files)
        write_json(directory / "summary.json", report)
        directory.rename(output)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("record", type=Path, help="已结束的多廊 SITL 航次目录")
    parser.add_argument("--output", type=Path, required=True, help="新的观察回放目录")
    parser.add_argument("--max-bin-bytes", type=int, default=DEFAULT_BIN, help="每卷稀疏表字节上限")
    args = parser.parse_args()
    try:
        report = export(args.record, args.output, max_bin_bytes=args.max_bin_bytes)
    except (OSError, TypeError, KeyError, RuntimeError, ValueError, sqlite3.Error) as exc:
        parser.error(f"航次导出失败 {exc}")
    print(json.dumps(report, ensure_ascii=False))


if __name__ == "__main__":
    main()
